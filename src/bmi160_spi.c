#define _POSIX_C_SOURCE 200809L
#include <errno.h>
#include <fcntl.h>
#include <linux/spi/spidev.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <time.h>
#include <unistd.h>
#include "bmi160.h"

#define SPI_SPEED_HZ UINT32_C(1000000)
#define FIFO_CAPACITY 1024
#define MAX_REGISTER_BYTES FIFO_CAPACITY
#define ACC_CONF_RESET UINT8_C(0x28)
#define ACC_RANGE_RESET UINT8_C(0x03)
#define RESET_READY_ATTEMPTS 50
/* Header mode with gyroscope and accelerometer frames; sensortime frames stay disabled. */
#define FIFO_CONFIG_1_VALUE (BMI160_FIFO_HEAD_ENABLE | BMI160_FIFO_G_A_ENABLE)
#define FIFO_GA_FRAME_BYTES (1 + BMI160_FIFO_GA_LENGTH)
/* At 100 Hz the FIFO holds about 780 ms of frames, so 50 ms polling leaves a wide margin. */
#define FIFO_POLL_MS 50
#define FIFO_STALL_POLLS 10

struct imu_sample {
  int16_t ax, ay, az, gx, gy, gz;
};

struct fifo_batch {
  struct imu_sample samples[FIFO_CAPACITY / FIFO_GA_FRAME_BYTES];
  size_t count;
  unsigned int skipped_frames;
  /* The sensor reports 0xff when 255 or more frames were lost. */
  int skip_count_saturated;
  unsigned int single_sensor_frames;
};

/* The upstream callbacks have no context pointer; this example owns one device. */
static int spi_fd = -1;
static int trace_spi;

static void delay_ms(uint32_t milliseconds) {
  struct timespec delay = {
    .tv_sec = (time_t)(milliseconds / 1000),
    .tv_nsec = (long)(milliseconds % 1000) * 1000000L
  };
  while (nanosleep(&delay, &delay) < 0) {
    if (errno != EINTR) {
      perror("nanosleep");
      exit(EXIT_FAILURE);
    }
  }
}

static int open_spi(const char *path) {
  uint8_t mode = SPI_MODE_0;
  uint8_t bits = 8;
  uint32_t speed = SPI_SPEED_HZ;
  spi_fd = open(path, O_RDWR | O_CLOEXEC);
  if (spi_fd < 0) {
    perror(path);
    return -1;
  }
  if (ioctl(spi_fd, SPI_IOC_WR_MODE, &mode) < 0 ||
      ioctl(spi_fd, SPI_IOC_WR_BITS_PER_WORD, &bits) < 0 ||
      ioctl(spi_fd, SPI_IOC_WR_MAX_SPEED_HZ, &speed) < 0) {
    perror("SPI configuration");
    close(spi_fd);
    spi_fd = -1;
    return -1;
  }
  return 0;
}

static int8_t transfer(uint8_t reg, uint8_t *data, uint16_t length, int reading) {
  uint8_t tx[MAX_REGISTER_BYTES + 1] = {0};
  uint8_t rx[MAX_REGISTER_BYTES + 1] = {0};
  if (data == NULL || length == 0 || length > MAX_REGISTER_BYTES) {
    return BMI160_E_INVALID_INPUT;
  }
  tx[0] = reg;
  if (!reading) {
    memcpy(tx + 1, data, length);
  }
  /* One message keeps CS asserted across the address and all data bytes. */
  struct spi_ioc_transfer message = {
    .tx_buf = (uintptr_t)tx,
    .rx_buf = (uintptr_t)rx,
    .len = (uint32_t)length + 1,
    .speed_hz = SPI_SPEED_HZ,
    .bits_per_word = 8
  };
  int transferred = ioctl(spi_fd, SPI_IOC_MESSAGE(1), &message);
  if (transferred < 0) {
    perror("SPI transfer");
    return BMI160_E_COM_FAIL;
  }
  if (transferred != (int)message.len) {
    fprintf(stderr, "Incomplete SPI transfer: %d of %u bytes\n", transferred, message.len);
    return BMI160_E_COM_FAIL;
  }
  if (trace_spi) {
    fprintf(stderr, "SPI TX:");
    for (uint32_t i = 0; i < message.len; ++i) {
      fprintf(stderr, " %02x", tx[i]);
    }
    fprintf(stderr, " | RX:");
    for (uint32_t i = 0; i < message.len; ++i) {
      fprintf(stderr, " %02x", rx[i]);
    }
    fputc('\n', stderr);
  }
  if (reading) {
    /* BMI160 returns data immediately after the address; no extra dummy byte. */
    memcpy(data, rx + 1, length);
  }
  return BMI160_OK;
}

static int8_t spi_read(uint8_t id, uint8_t reg, uint8_t *data, uint16_t length) {
  (void)id;
  int8_t result = transfer(reg, data, length, 1);
  if (result == BMI160_OK && reg == (BMI160_SPI_COMM_TEST_ADDR | BMI160_SPI_RD_MASK)) {
    /* Allow SPI selection to settle, including reselection after soft reset. */
    delay_ms(1);
  }
  return result;
}

static int8_t spi_write(uint8_t id, uint8_t reg, uint8_t *data, uint16_t length) {
  (void)id;
  return transfer(reg, data, length, 0);
}

static int probe_sensor(void) {
  uint8_t discarded;
  delay_ms(10);
  int8_t result = spi_read(0, BMI160_SPI_COMM_TEST_ADDR | BMI160_SPI_RD_MASK, &discarded, 1);
  if (result != BMI160_OK) {
    fprintf(stderr, "SPI selection read failed: %d\n", result);
    return EXIT_FAILURE;
  }
  int exit_code = EXIT_SUCCESS;
  for (unsigned int attempt = 0; attempt < 10; ++attempt) {
    uint8_t chip_id = 0;
    result = spi_read(0, BMI160_CHIP_ID_ADDR | BMI160_SPI_RD_MASK, &chip_id, 1);
    if (result != BMI160_OK) {
      fprintf(stderr, "CHIP_ID read %u failed: %d\n", attempt + 1, result);
      return EXIT_FAILURE;
    }
    printf("CHIP_ID[%u] = 0x%02x (expected 0x%02x)\n", attempt + 1, chip_id, BMI160_CHIP_ID);
    if (chip_id != BMI160_CHIP_ID) {
      exit_code = EXIT_FAILURE;
    }
    delay_ms(10);
  }
  return exit_code;
}

/* The driver preserves fields matching its cached defaults, so an unready read must not
 * become the configuration written back to the device. */
static int8_t wait_for_reset_defaults(const struct bmi160_dev *sensor) {
  uint8_t defaults[2] = {0};
  for (unsigned int attempt = 0; attempt < RESET_READY_ATTEMPTS; ++attempt) {
    int8_t result = bmi160_get_regs(BMI160_ACCEL_CONFIG_ADDR, defaults, sizeof(defaults), sensor);
    if (result != BMI160_OK) {
      return result;
    }
    if (defaults[0] == ACC_CONF_RESET && defaults[1] == ACC_RANGE_RESET) {
      return BMI160_OK;
    }
    /* A selection read issued while the sensor restarts may not take effect; reselecting is
     * harmless, and spi_read waits after it, which paces this loop. */
    uint8_t discarded;
    result = bmi160_get_regs(BMI160_SPI_COMM_TEST_ADDR, &discarded, 1, sensor);
    if (result != BMI160_OK) {
      return result;
    }
  }
  fprintf(stderr, "Registers did not reach reset defaults: ACC_CONF=0x%02x ACC_RANGE=0x%02x "
          "(expected 28 03)\n", defaults[0], defaults[1]);
  return BMI160_E_INVALID_CONFIG;
}

/* Flushes after enabling so the first frames come from the configured, running sensors. */
static int8_t start_fifo(const struct bmi160_dev *sensor) {
  uint8_t config = FIFO_CONFIG_1_VALUE;
  int8_t result = bmi160_set_regs(BMI160_FIFO_CONFIG_1_ADDR, &config, 1, sensor);
  if (result != BMI160_OK) {
    return result;
  }
  result = bmi160_get_regs(BMI160_FIFO_CONFIG_1_ADDR, &config, 1, sensor);
  if (result != BMI160_OK) {
    return result;
  }
  if (config != FIFO_CONFIG_1_VALUE) {
    fprintf(stderr, "FIFO configuration readback failed: FIFO_CONFIG_1=0x%02x (expected 0x%02x)\n",
            config, FIFO_CONFIG_1_VALUE);
    return BMI160_E_INVALID_CONFIG;
  }
  return bmi160_set_fifo_flush(sensor);
}

static int8_t init_sensor(struct bmi160_dev *sensor) {
  *sensor = (struct bmi160_dev){
    .intf = BMI160_SPI_INTF,
    .read = spi_read,
    .write = spi_write,
    .delay_ms = delay_ms
  };
  delay_ms(10);
  int8_t result = bmi160_init(sensor);
  if (result != BMI160_OK) {
    fprintf(stderr, "Initialization stage failed: chip identification or soft reset\n");
    return result;
  }
  result = wait_for_reset_defaults(sensor);
  if (result != BMI160_OK) {
    fprintf(stderr, "Initialization stage failed: waiting for reset defaults\n");
    return result;
  }
  sensor->accel_cfg.odr = BMI160_ACCEL_ODR_100HZ;
  sensor->accel_cfg.range = BMI160_ACCEL_RANGE_2G;
  sensor->accel_cfg.bw = BMI160_ACCEL_BW_NORMAL_AVG4;
  sensor->accel_cfg.power = BMI160_ACCEL_NORMAL_MODE;
  sensor->gyro_cfg.odr = BMI160_GYRO_ODR_100HZ;
  sensor->gyro_cfg.range = BMI160_GYRO_RANGE_2000_DPS;
  sensor->gyro_cfg.bw = BMI160_GYRO_BW_NORMAL_MODE;
  sensor->gyro_cfg.power = BMI160_GYRO_NORMAL_MODE;
  result = bmi160_set_sens_conf(sensor);
  if (result != BMI160_OK) {
    fprintf(stderr, "Initialization stage failed: sensor configuration\n");
    uint8_t config[4];
    int8_t read_result = bmi160_get_regs(BMI160_ACCEL_CONFIG_ADDR, config, sizeof(config), sensor);
    if (read_result == BMI160_OK) {
      fprintf(stderr, "Configuration readback: ACC_CONF=0x%02x ACC_RANGE=0x%02x "
              "GYR_CONF=0x%02x GYR_RANGE=0x%02x (expected 28 03 28 00)\n",
              config[0], config[1], config[2], config[3]);
    } else {
      fprintf(stderr, "Configuration diagnostic read failed: %d\n", read_result);
    }
    return result;
  }
  uint8_t state[2];
  result = bmi160_get_regs(BMI160_ERROR_REG_ADDR, state, sizeof(state), sensor);
  if (result != BMI160_OK) {
    return result;
  }
  if (state[0] != 0 || (state[1] & 0x3c) != 0x14) {
    fprintf(stderr, "Unexpected ERR_REG=0x%02x, PMU_STATUS=0x%02x\n", state[0], state[1]);
    return BMI160_E_INVALID_CONFIG;
  }
  uint8_t config[4];
  const uint8_t expected[] = {0x28, 0x03, 0x28, 0x00};
  result = bmi160_get_regs(BMI160_ACCEL_CONFIG_ADDR, config, sizeof(config), sensor);
  if (result != BMI160_OK) {
    return result;
  }
  if (memcmp(config, expected, sizeof(expected)) != 0) {
    fprintf(stderr, "Sensor configuration readback failed\n");
    return BMI160_E_INVALID_CONFIG;
  }
  result = start_fifo(sensor);
  if (result != BMI160_OK) {
    fprintf(stderr, "Initialization stage failed: FIFO setup\n");
  }
  return result;
}

static int16_t read_le16(const uint8_t *bytes) {
  return (int16_t)(uint16_t)(bytes[0] | (bytes[1] << 8));
}

/* Parses complete header-mode FIFO frames. Returns -1 for an unrecognized frame header. */
static int parse_fifo(const uint8_t *data, size_t length, struct fifo_batch *batch) {
  memset(batch, 0, sizeof(*batch));
  size_t index = 0;
  while (index < length) {
    uint8_t header = data[index] & BMI160_FIFO_TAG_INTR_MASK;
    size_t payload;
    switch (header) {
    case BMI160_FIFO_HEAD_G_A:
      payload = BMI160_FIFO_GA_LENGTH;
      break;
    case BMI160_FIFO_HEAD_A:
    case BMI160_FIFO_HEAD_G:
      payload = BMI160_FIFO_A_LENGTH;
      break;
    case BMI160_FIFO_HEAD_SKIP_FRAME:
    case BMI160_FIFO_HEAD_INPUT_CONFIG:
      payload = 1;
      break;
    case BMI160_FIFO_HEAD_SENSOR_TIME:
      payload = 3;
      break;
    case BMI160_FIFO_HEAD_OVER_READ:
      return 0;
    default:
      fprintf(stderr, "Unknown FIFO frame header 0x%02x at byte %zu\n", data[index], index);
      return -1;
    }
    if (index + 1 + payload > length) {
      /* A read can end inside a frame, for example when a skip frame is inserted after the
       * fill level was read; the sensor delivers that frame again on the next read. */
      return 0;
    }
    const uint8_t *frame = data + index + 1;
    if (header == BMI160_FIFO_HEAD_G_A) {
      batch->samples[batch->count++] = (struct imu_sample){
        .gx = read_le16(frame), .gy = read_le16(frame + 2), .gz = read_le16(frame + 4),
        .ax = read_le16(frame + 6), .ay = read_le16(frame + 8), .az = read_le16(frame + 10)
      };
    } else if (header == BMI160_FIFO_HEAD_SKIP_FRAME) {
      batch->skipped_frames += frame[0];
      batch->skip_count_saturated |= frame[0] == UINT8_MAX;
    } else if (header == BMI160_FIFO_HEAD_A || header == BMI160_FIFO_HEAD_G) {
      ++batch->single_sensor_frames;
    }
    index += 1 + payload;
  }
  return 0;
}

static int8_t read_fifo(const struct bmi160_dev *sensor, uint8_t *buffer, uint16_t *length) {
  uint8_t counter[2];
  int8_t result = bmi160_get_regs(BMI160_FIFO_LENGTH_ADDR, counter, sizeof(counter), sensor);
  if (result != BMI160_OK) {
    return result;
  }
  *length = (uint16_t)(counter[0] | ((counter[1] & BMI160_FIFO_BYTE_COUNTER_MASK) << 8));
  if (*length > FIFO_CAPACITY) {
    fprintf(stderr, "FIFO length %u exceeds capacity %d\n", *length, FIFO_CAPACITY);
    return BMI160_E_OUT_OF_RANGE;
  }
  if (*length == 0) {
    return BMI160_OK;
  }
  return bmi160_get_regs(BMI160_FIFO_DATA_ADDR, buffer, *length, sensor);
}

/* Writes CSV rows for samples drained from the FIFO. Returns 0 after `samples` rows. */
static int stream_samples(const struct bmi160_dev *sensor, unsigned long samples, FILE *out) {
  uint8_t fifo[FIFO_CAPACITY];
  struct fifo_batch batch;
  unsigned long sample = 0;
  unsigned int idle_polls = 0;
  fputs("sample,ax_raw,ay_raw,az_raw,gx_raw,gy_raw,gz_raw,ax_g,ay_g,az_g,gx_dps,gy_dps,gz_dps\n", out);
  while (sample < samples) {
    delay_ms(FIFO_POLL_MS);
    uint16_t length = 0;
    int8_t result = read_fifo(sensor, fifo, &length);
    if (result != BMI160_OK) {
      fprintf(stderr, "Reading FIFO failed: %d\n", result);
      return -1;
    }
    if (parse_fifo(fifo, length, &batch) < 0) {
      return -1;
    }
    if (batch.skipped_frames > 0) {
      fprintf(stderr, "FIFO overflowed: %s%u frames lost before sample %lu\n",
              batch.skip_count_saturated ? "at least " : "", batch.skipped_frames, sample);
    }
    if (batch.single_sensor_frames > 0) {
      fprintf(stderr, "Discarded %u single-sensor FIFO frames\n", batch.single_sensor_frames);
    }
    if (batch.count == 0) {
      if (++idle_polls >= FIFO_STALL_POLLS) {
        fprintf(stderr, "No FIFO data for %d ms\n", FIFO_STALL_POLLS * FIFO_POLL_MS);
        return -1;
      }
      continue;
    }
    idle_polls = 0;
    for (size_t i = 0; i < batch.count && sample < samples; ++i, ++sample) {
      const struct imu_sample *s = &batch.samples[i];
      fprintf(out, "%lu,%d,%d,%d,%d,%d,%d,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f\n",
              sample, s->ax, s->ay, s->az, s->gx, s->gy, s->gz,
              s->ax / 16384.0, s->ay / 16384.0, s->az / 16384.0,
              s->gx / 16.4, s->gy / 16.4, s->gz / 16.4);
    }
    if (ferror(out)) {
      fprintf(stderr, "Writing samples failed\n");
      return -1;
    }
  }
  return 0;
}

int main(int argc, char **argv) {
  unsigned long samples = 100;
  trace_spi = argc > 2 && strcmp(argv[argc - 1], "--trace") == 0;
  if (trace_spi) {
    --argc;
  }
  if (argc < 2 || argc > 3) {
    fprintf(stderr, "Usage: %s /dev/spidevB.C [samples: 1..1000000 | --probe] [--trace]\n", argv[0]);
    return EXIT_FAILURE;
  }
  int probe_only = argc == 3 && strcmp(argv[2], "--probe") == 0;
  if (argc == 3 && !probe_only) {
    char *end;
    errno = 0;
    samples = strtoul(argv[2], &end, 10);
    if (errno != 0 || argv[2][0] < '0' || argv[2][0] > '9' ||
        *end != '\0' || samples == 0 || samples > 1000000) {
      fprintf(stderr, "Sample count must be an integer from 1 to 1000000\n");
      return EXIT_FAILURE;
    }
  }
  if (open_spi(argv[1]) < 0) {
    return EXIT_FAILURE;
  }
  struct bmi160_dev sensor;
  int exit_code = EXIT_FAILURE;
  if (probe_only) {
    exit_code = probe_sensor();
    goto done;
  }
  int8_t result = init_sensor(&sensor);
  if (result != BMI160_OK) {
    fprintf(stderr, "BMI160 initialization failed: %d (last CHIP_ID=0x%02x, expected 0x%02x)\n",
            result, sensor.chip_id, BMI160_CHIP_ID);
    goto done;
  }
  trace_spi = 0;
  fprintf(stderr, "BMI160 0x%02x: SPI mode 0, 1 MHz; 100 Hz, +/-2 g, +/-2000 dps; FIFO\n",
          sensor.chip_id);
  if (stream_samples(&sensor, samples, stdout) < 0) {
    goto done;
  }
  exit_code = EXIT_SUCCESS;
done:
  close(spi_fd);
  spi_fd = -1;
  return exit_code;
}
