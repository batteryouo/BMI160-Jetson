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
    } else {
      registers[reg] = tx[1];
      if (invalid_accel_write && reg == 0x40) {
        registers[reg] &= 0xf0;
      }
    }
  }
  return (int)message->len;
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
  CHECK(wait_for_data(&sensor) == -1);
  registers[0x1b] = 0xc0;
  CHECK(wait_for_data(&sensor) == 0);
  const uint8_t raw[] = {0x00, 0x80, 0xff, 0x7f, 0xff, 0xff, 0x00, 0x40, 0x00, 0xc0, 0x00, 0x00};
  memcpy(registers + 0x0c, raw, sizeof(raw));
  struct bmi160_sensor_data accel = {0};
  struct bmi160_sensor_data gyro = {0};
  CHECK(bmi160_get_sensor_data(BMI160_BOTH_ACCEL_AND_GYRO, &accel, &gyro, &sensor) == BMI160_OK);
  CHECK(gyro.x == -32768 && gyro.y == 32767 && gyro.z == -1);
  CHECK(accel.x == 16384 && accel.y == -16384 && accel.z == 0);
  CHECK(registers[0x1b] == 0);
  fail_transfer = 1;
  CHECK(wait_for_data(&sensor) == -1);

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
  uint8_t data[33] = {0};
  CHECK(spi_read(0, 0x80, data, sizeof(data)) == BMI160_E_INVALID_INPUT);
  CHECK(spi_read(0, 0x80, NULL, 1) == BMI160_E_INVALID_INPUT);
  CHECK(spi_write(0, 0, data, 0) == BMI160_E_INVALID_INPUT);
  puts("SPI initialization, framing, signed samples, timeouts, and failure checks passed.");
  return EXIT_SUCCESS;
}
