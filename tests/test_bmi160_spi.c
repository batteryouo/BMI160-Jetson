#define main example_main
#include "../src/bmi160_spi.c"
#undef main
#include <stdarg.h>

#define CHECK(expression) do { \
  if (!(expression)) { \
    fprintf(stderr, "Check failed at line %d: %s\n", __LINE__, #expression); \
    exit(EXIT_FAILURE); \
  } \
} while (0)

static uint8_t registers[128];
static unsigned int resets;
static unsigned int selections;
static unsigned int writes;
static uint32_t elapsed_ms;
static uint32_t reset_ms;
static uint32_t selection_ms;
static uint32_t reset_settle_ms;
static int selected;
static int fail_transfer;
static int short_transfer;
static int fail_configuration;
static int ignore_power;
static int corrupt_config;
static int invalid_accel_write;
static int closed;
static uint8_t chip_id;
static uint8_t device_error;
static uint32_t accel_ready_ms;
static uint32_t gyro_ready_ms;
static uint8_t fifo_data[FIFO_CAPACITY];
static size_t fifo_fill;
static uint32_t fifo_flush_ms;
static unsigned int fifo_flushes;
static unsigned int fifo_frames;
static unsigned int fifo_lost;
static unsigned int fifo_pending_skip;
static int fifo_paused;
static int skip_before_next_data_read;
static unsigned int last_skip_reported;

static void put_le16(uint8_t *bytes, int16_t value) {
  bytes[0] = (uint8_t)((uint16_t)value & 0xff);
  bytes[1] = (uint8_t)((uint16_t)value >> 8);
}

/* Appends one gyro+accel frame per 10 ms since the last flush, as the sensor does at 100 Hz.
 * When full, the oldest frame is overwritten and a skip frame is owed to the next read. */
static void fill_fifo(void) {
  if (fifo_flushes == 0 || fifo_paused) {
    return;
  }
  while (fifo_frames < (elapsed_ms - fifo_flush_ms) / 10) {
    if (fifo_fill + FIFO_GA_FRAME_BYTES > FIFO_CAPACITY) {
      memmove(fifo_data, fifo_data + FIFO_GA_FRAME_BYTES, fifo_fill - FIFO_GA_FRAME_BYTES);
      fifo_fill -= FIFO_GA_FRAME_BYTES;
      ++fifo_lost;
      ++fifo_pending_skip;
    }
    uint8_t *frame = fifo_data + fifo_fill;
    int16_t n = (int16_t)fifo_frames;
    frame[0] = BMI160_FIFO_HEAD_G_A;
    put_le16(frame + 1, n);
    put_le16(frame + 3, (int16_t)-n);
    put_le16(frame + 5, -1);
    put_le16(frame + 7, 0);
    put_le16(frame + 9, 0);
    put_le16(frame + 11, 16384);
    fifo_fill += FIFO_GA_FRAME_BYTES;
    ++fifo_frames;
  }
}

/* A skip frame owed when the fill level was read is counted in it. One owed only afterwards,
 * forced by skip_before_next_data_read, makes the read end partway through a frame. Only fully
 * delivered frames leave the FIFO. */
static void read_fifo_data(uint8_t *out, size_t requested) {
  if (skip_before_next_data_read) {
    skip_before_next_data_read = 0;
    ++fifo_pending_skip;
  }
  size_t index = 0;
  if (fifo_pending_skip > 0 && requested >= 2) {
    out[index++] = BMI160_FIFO_HEAD_SKIP_FRAME;
    last_skip_reported = fifo_pending_skip > UINT8_MAX ? UINT8_MAX : fifo_pending_skip;
    out[index++] = (uint8_t)last_skip_reported;
    fifo_pending_skip = 0;
  }
  size_t available = requested - index < fifo_fill ? requested - index : fifo_fill;
  memcpy(out + index, fifo_data, available);
  memset(out + index + available, BMI160_FIFO_HEAD_OVER_READ, requested - index - available);
  size_t consumed = available / FIFO_GA_FRAME_BYTES * FIFO_GA_FRAME_BYTES;
  memmove(fifo_data, fifo_data + consumed, fifo_fill - consumed);
  fifo_fill -= consumed;
}

static void reset_registers(void) {
  memset(registers, 0, sizeof(registers));
  registers[0x00] = chip_id;
  registers[0x02] = device_error;
  registers[0x40] = 0x28;
  registers[0x41] = 0x03;
  registers[0x42] = 0x28;
  registers[0x43] = 0x00;
  selected = 0;
}

static void reset_fixture(void) {
  resets = 0;
  selections = 0;
  writes = 0;
  elapsed_ms = 0;
  reset_ms = 0;
  selection_ms = 0;
  reset_settle_ms = 0;
  fail_transfer = 0;
  short_transfer = 0;
  fail_configuration = 0;
  ignore_power = 0;
  corrupt_config = 0;
  invalid_accel_write = 0;
  trace_spi = 0;
  closed = 0;
  chip_id = 0xd1;
  device_error = 0;
  accel_ready_ms = UINT32_MAX;
  gyro_ready_ms = UINT32_MAX;
  fifo_fill = 0;
  fifo_flush_ms = 0;
  fifo_flushes = 0;
  fifo_frames = 0;
  fifo_lost = 0;
  fifo_pending_skip = 0;
  fifo_paused = 0;
  skip_before_next_data_read = 0;
  last_skip_reported = 0;
  spi_fd = 7;
  reset_registers();
}

int __wrap_open(const char *path, int flags, ...) {
  CHECK(strcmp(path, "/dev/fake-spi") == 0);
  CHECK(flags == (O_RDWR | O_CLOEXEC));
  return 7;
}

int __wrap_close(int fd) {
  CHECK(fd == 7);
  ++closed;
  return 0;
}

int __wrap_nanosleep(const struct timespec *requested, struct timespec *remaining) {
  (void)remaining;
  elapsed_ms += (uint32_t)requested->tv_sec * 1000 + (uint32_t)requested->tv_nsec / 1000000;
  return 0;
}

int __wrap_ioctl(int fd, unsigned long request, ...) {
  CHECK(fd == 7);
  va_list args;
  va_start(args, request);
  void *argument = va_arg(args, void *);
  va_end(args);
  if (request != SPI_IOC_MESSAGE(1)) {
    if (fail_configuration) {
      errno = EINVAL;
      return -1;
    }
    if (request == SPI_IOC_WR_MODE) {
      CHECK(*(uint8_t *)argument == SPI_MODE_0);
    } else if (request == SPI_IOC_WR_BITS_PER_WORD) {
      CHECK(*(uint8_t *)argument == 8);
    } else {
      CHECK(request == SPI_IOC_WR_MAX_SPEED_HZ);
      CHECK(*(uint32_t *)argument == 1000000);
    }
    return 0;
  }
  if (fail_transfer) {
    errno = EIO;
    return -1;
  }
  struct spi_ioc_transfer *message = argument;
  CHECK(message->len >= 2 && message->len <= MAX_REGISTER_BYTES + 1);
  CHECK(message->bits_per_word == 8 && message->speed_hz == 1000000);
  CHECK(message->cs_change == 0);
  if (short_transfer) {
    return (int)message->len - 1;
  }
  const uint8_t *tx = (const uint8_t *)(uintptr_t)message->tx_buf;
  uint8_t *rx = (uint8_t *)(uintptr_t)message->rx_buf;
  uint8_t reg = tx[0] & 0x7f;
  int reading = (tx[0] & 0x80) != 0;
  memset(rx, 0, message->len);
  rx[0] = 0xa5;
  if (reading && reg == 0x7f) {
    CHECK(elapsed_ms >= reset_ms + 1);
    selected = 1;
    selection_ms = elapsed_ms;
    ++selections;
    return (int)message->len;
  }
  CHECK(selected);
  if (reading && ((selections > 1 && elapsed_ms < selection_ms + 1) ||
                  (resets > 0 && elapsed_ms < reset_ms + reset_settle_ms))) {
    return (int)message->len;
  }
  if (elapsed_ms >= accel_ready_ms) {
    registers[0x03] |= 0x10;
  }
  if (elapsed_ms >= gyro_ready_ms) {
    registers[0x03] |= 0x04;
  }
  if (reading && reg == BMI160_FIFO_LENGTH_ADDR) {
    CHECK(message->len == 3);
    fill_fifo();
    size_t level = fifo_fill + (fifo_pending_skip > 0 ? 2 : 0);
    rx[1] = (uint8_t)(level & 0xff);
    rx[2] = (uint8_t)(level >> 8);
    return (int)message->len;
  }
  if (reading && reg == BMI160_FIFO_DATA_ADDR) {
    read_fifo_data(rx + 1, message->len - 1);
    return (int)message->len;
  }
  if (reading) {
    CHECK((unsigned int)reg + message->len - 1 <= sizeof(registers));
    memcpy(rx + 1, registers + reg, message->len - 1);
    if (corrupt_config && reg == 0x40 && message->len == 5) {
      rx[1] ^= 1;
    }
    if (reg <= 0x02 && (unsigned int)reg + message->len - 1 > 0x02) {
      registers[0x02] &= 0x01;
    }
    if (reg == 0x0c) {
      registers[0x1b] = 0;
    }
  } else {
    ++writes;
    CHECK(message->len == 2);
    if (reg == 0x7e && tx[1] == 0xb6) {
      ++resets;
      reset_ms = elapsed_ms;
      reset_registers();
    } else if (reg == 0x7e && tx[1] == 0x11) {
      if ((registers[0x40] & 0x0f) == 0) {
        registers[0x02] = 0x02;
      }
      if (!ignore_power) {
        accel_ready_ms = elapsed_ms + 5;
      }
    } else if (reg == 0x7e && tx[1] == 0x15) {
      if (!ignore_power) {
        gyro_ready_ms = elapsed_ms + 80;
      }
    } else if (reg == 0x7e && tx[1] == BMI160_FIFO_FLUSH_VALUE) {
      CHECK(registers[BMI160_FIFO_CONFIG_1_ADDR] == FIFO_CONFIG_1_VALUE);
      ++fifo_flushes;
      fifo_flush_ms = elapsed_ms;
      fifo_fill = 0;
      fifo_frames = 0;
      fifo_lost = 0;
      fifo_pending_skip = 0;
    } else {
      registers[reg] = tx[1];
      if (invalid_accel_write && reg == 0x40) {
        registers[reg] &= 0xf0;
      }
    }
  }
  return (int)message->len;
}

/* Returns the number of lines in `out`; fails unless one line starts with `prefix`. */
static size_t count_lines(FILE *out, const char *prefix) {
  char line[256];
  size_t lines = 0;
  int found = 0;
  rewind(out);
  while (fgets(line, sizeof(line), out) != NULL) {
    ++lines;
    found |= strncmp(line, prefix, strlen(prefix)) == 0;
  }
  CHECK(found);
  return lines;
}

/* Checks that `out` has a header and `rows` rows numbered from 0 whose simulated frames are
 * consecutive, and returns the frame number of the first row. */
static int first_frame_of_rows(FILE *out, unsigned long rows) {
  char line[256];
  int first = -1;
  rewind(out);
  CHECK(fgets(line, sizeof(line), out) != NULL && strncmp(line, "sample,", 7) == 0);
  for (unsigned long row = 0; row < rows; ++row) {
    unsigned long sample;
    int gx;
    CHECK(fgets(line, sizeof(line), out) != NULL);
    CHECK(sscanf(line, "%lu,%*d,%*d,%*d,%d,", &sample, &gx) == 2);
    if (row == 0) {
      first = gx;
    }
    CHECK(sample == row && gx == first + (int)row);
  }
  CHECK(fgets(line, sizeof(line), out) == NULL);
  return first;
}

int main(void) {
  struct bmi160_dev sensor;
  reset_fixture();
  char *probe_args[] = {"bmi160_spi", "/dev/fake-spi", "--probe"};
  CHECK(example_main(3, probe_args) == EXIT_SUCCESS);
  CHECK(resets == 0 && selections == 1 && writes == 0 && closed == 1);
  CHECK(spi_fd == -1);
  reset_fixture();
  char *trace_args[] = {"bmi160_spi", "/dev/fake-spi", "--probe", "--trace"};
  CHECK(example_main(4, trace_args) == EXIT_SUCCESS);
  CHECK(resets == 0 && selections == 1 && writes == 0 && closed == 1);
  reset_fixture();
  chip_id = 0xff;
  reset_registers();
  CHECK(probe_sensor() == EXIT_FAILURE);
  CHECK(resets == 0 && writes == 0);
  reset_fixture();
  fail_transfer = 1;
  CHECK(probe_sensor() == EXIT_FAILURE);
  CHECK(writes == 0);
  reset_fixture();
  CHECK(open_spi("/dev/fake-spi") == 0);
  CHECK(init_sensor(&sensor) == BMI160_OK);
  CHECK(resets == 1 && selections == 2);
  CHECK(elapsed_ms >= 95);
  CHECK((registers[0x03] & 0x3c) == 0x14);
  CHECK(registers[BMI160_FIFO_CONFIG_1_ADDR] == FIFO_CONFIG_1_VALUE && fifo_flushes == 1);
  FILE *out = tmpfile();
  CHECK(out != NULL);
  CHECK(stream_samples(&sensor, 25, out) == 0);
  CHECK(count_lines(out, "3,0,0,16384,3,-3,-1,0.000000,0.000000,1.000000,0.182927,-0.182927,"
                    "-0.060976\n") == 26);
  CHECK(first_frame_of_rows(out, 25) == 0);
  fclose(out);
  reset_fixture();
  CHECK(init_sensor(&sensor) == BMI160_OK);
  elapsed_ms += 2000;
  out = tmpfile();
  CHECK(stream_samples(&sensor, 100, out) == 0);
  CHECK(fifo_lost > 0 && first_frame_of_rows(out, 100) == (int)fifo_lost);
  CHECK(last_skip_reported == fifo_lost);
  fclose(out);
  reset_fixture();
  CHECK(init_sensor(&sensor) == BMI160_OK);
  elapsed_ms += 5000;
  out = tmpfile();
  CHECK(stream_samples(&sensor, 50, out) == 0);
  CHECK(fifo_lost > UINT8_MAX && last_skip_reported == UINT8_MAX);
  CHECK(first_frame_of_rows(out, 50) == (int)fifo_lost);
  fclose(out);
  reset_fixture();
  CHECK(init_sensor(&sensor) == BMI160_OK);
  skip_before_next_data_read = 1;
  out = tmpfile();
  CHECK(stream_samples(&sensor, 20, out) == 0);
  CHECK(fifo_pending_skip == 0 && first_frame_of_rows(out, 20) == 0);
  fclose(out);
  fifo_paused = 1;
  uint32_t stalled_from = elapsed_ms;
  out = tmpfile();
  CHECK(stream_samples(&sensor, 1, out) == -1);
  CHECK(elapsed_ms - stalled_from == FIFO_STALL_POLLS * FIFO_POLL_MS);
  fclose(out);
  fail_transfer = 1;
  out = tmpfile();
  CHECK(stream_samples(&sensor, 1, out) == -1);
  fclose(out);

  struct fifo_batch batch;
  const uint8_t frames[] = {
    0x8d, 0x00, 0x80, 0xff, 0x7f, 0xff, 0xff, 0x00, 0x40, 0x00, 0xc0, 0x00, 0x00,
    BMI160_FIFO_HEAD_SKIP_FRAME, 3,
    BMI160_FIFO_HEAD_SENSOR_TIME, 1, 2, 3,
    BMI160_FIFO_HEAD_INPUT_CONFIG, 0,
    BMI160_FIFO_HEAD_A, 1, 2, 3, 4, 5, 6,
    BMI160_FIFO_HEAD_G_A, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    BMI160_FIFO_HEAD_OVER_READ, BMI160_FIFO_HEAD_OVER_READ
  };
  CHECK(parse_fifo(frames, sizeof(frames), &batch) == 0);
  CHECK(batch.count == 2 && batch.skipped_frames == 3 && batch.single_sensor_frames == 1);
  CHECK(batch.samples[0].gx == -32768 && batch.samples[0].gy == 32767 && batch.samples[0].gz == -1);
  CHECK(batch.samples[0].ax == 16384 && batch.samples[0].ay == -16384 && batch.samples[0].az == 0);
  const uint8_t partial[] = {BMI160_FIFO_HEAD_SKIP_FRAME, 1, BMI160_FIFO_HEAD_G_A,
                             0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, BMI160_FIFO_HEAD_G_A, 1, 2, 3};
  CHECK(parse_fifo(partial, sizeof(partial), &batch) == 0);
  CHECK(batch.count == 1 && batch.skipped_frames == 1 && !batch.skip_count_saturated);
  const uint8_t saturated[] = {BMI160_FIFO_HEAD_SKIP_FRAME, UINT8_MAX};
  CHECK(parse_fifo(saturated, sizeof(saturated), &batch) == 0);
  CHECK(batch.skipped_frames == UINT8_MAX && batch.skip_count_saturated);
  const uint8_t unknown[] = {0x10, 0};
  CHECK(parse_fifo(unknown, sizeof(unknown), &batch) == -1);

  reset_fixture();
  chip_id = 0;
  reset_registers();
  CHECK(init_sensor(&sensor) == BMI160_E_DEV_NOT_FOUND);
  CHECK(resets == 0);
  reset_fixture();
  fail_transfer = 1;
  CHECK(init_sensor(&sensor) != BMI160_OK);
  reset_fixture();
  short_transfer = 1;
  CHECK(init_sensor(&sensor) != BMI160_OK);
  reset_fixture();
  reset_settle_ms = 10;
  CHECK(init_sensor(&sensor) == BMI160_OK);
  CHECK(resets == 1 && selections > 2);
  CHECK(registers[0x40] == 0x28 && registers[0x41] == 0x03);
  reset_fixture();
  reset_settle_ms = 1000;
  CHECK(init_sensor(&sensor) == BMI160_E_INVALID_CONFIG);
  CHECK(resets == 1 && writes == 1);
  reset_fixture();
  ignore_power = 1;
  CHECK(init_sensor(&sensor) == BMI160_E_INVALID_CONFIG);
  reset_fixture();
  invalid_accel_write = 1;
  CHECK(init_sensor(&sensor) == BMI160_E_ACCEL_ODR_BW_INVALID);
  CHECK(registers[0x40] == 0x20);
  CHECK(registers[0x02] == 0);
  reset_fixture();
  corrupt_config = 1;
  CHECK(init_sensor(&sensor) == BMI160_E_INVALID_CONFIG);
  reset_fixture();
  device_error = 1;
  reset_registers();
  CHECK(init_sensor(&sensor) != BMI160_OK);
  reset_fixture();
  fail_configuration = 1;
  CHECK(open_spi("/dev/fake-spi") == -1);
  CHECK(closed == 1 && spi_fd == -1);
  uint8_t data[MAX_REGISTER_BYTES + 1] = {0};
  CHECK(spi_read(0, 0x80, data, sizeof(data)) == BMI160_E_INVALID_INPUT);
  CHECK(spi_read(0, 0x80, NULL, 1) == BMI160_E_INVALID_INPUT);
  CHECK(spi_write(0, 0, data, 0) == BMI160_E_INVALID_INPUT);
  puts("SPI initialization, FIFO streaming and parsing, timeouts, and failure checks passed.");
  return EXIT_SUCCESS;
}
