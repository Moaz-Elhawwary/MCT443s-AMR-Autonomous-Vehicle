import struct
import time

try:
    from smbus2 import SMBus, i2c_msg
except ImportError:
    i2c_msg = None
    try:
        from smbus import SMBus
    except ImportError:
        SMBus = None


def available() -> bool:
    return SMBus is not None


class I2CDevice:

    def __init__(self, bus_num: int, address: int, retries: int = 3, retry_delay_s: float = 0.001):
        if SMBus is None:
            raise RuntimeError("Neither smbus2 nor smbus is installed (pip install smbus2 or apt install python3-smbus)")
        self.bus_num = int(bus_num)
        self.address = int(address)
        self.retries = max(1, int(retries))
        self.retry_delay_s = float(retry_delay_s)
        self.bus = SMBus(self.bus_num)

    def reopen(self):
        try:
            self.bus.close()
        except Exception:
            pass
        time.sleep(0.01)
        self.bus = SMBus(self.bus_num)

    def close(self):
        try:
            self.bus.close()
        except Exception:
            pass

    def write_byte(self, reg: int, val: int) -> None:
        last_err = None
        for _ in range(self.retries):
            try:
                self.bus.write_byte_data(self.address, reg, val & 0xFF)
                return
            except OSError as exc:
                last_err = exc
                time.sleep(self.retry_delay_s)
        raise last_err

    def write_bytes(self, reg: int, data: bytes) -> None:
        last_err = None
        payload = list(data)
        for _ in range(self.retries):
            try:
                self.bus.write_i2c_block_data(self.address, reg, payload)
                return
            except OSError as exc:
                last_err = exc
                time.sleep(self.retry_delay_s)
        raise last_err

    def read_bytes(self, reg: int, length: int) -> bytes:
        last_err = None
        for _ in range(self.retries):
            try:
                return bytes(self.bus.read_i2c_block_data(self.address, reg, length))
            except OSError as exc:
                last_err = exc
                time.sleep(self.retry_delay_s)
        raise last_err


MPU6050_REG_SMPLRT_DIV = 0x19
MPU6050_REG_CONFIG = 0x1A
MPU6050_REG_GYRO_CONFIG = 0x1B
MPU6050_REG_ACCEL_CONFIG = 0x1C
MPU6050_REG_ACCEL_XOUT_H = 0x3B
MPU6050_REG_PWR_MGMT_1 = 0x6B
MPU6050_REG_WHO_AM_I = 0x75

MPU6050_GYRO_RANGES = {
    250: (0x00, 131.0),
    500: (0x08, 65.5),
    1000: (0x10, 32.8),
    2000: (0x18, 16.4),
}
MPU6050_ACCEL_RANGES = {
    2: (0x00, 16384.0),
    4: (0x08, 8192.0),
    8: (0x10, 4096.0),
    16: (0x18, 2048.0),
}


def mpu6050_init(dev: I2CDevice, gyro_range_dps: int = 250, accel_range_g: int = 2,
                 dlpf_cfg: int = 3, sample_rate_hz: int = 100):
    if gyro_range_dps not in MPU6050_GYRO_RANGES:
        raise ValueError(f"Unsupported MPU6050 gyro range: {gyro_range_dps}")
    if accel_range_g not in MPU6050_ACCEL_RANGES:
        raise ValueError(f"Unsupported MPU6050 accel range: {accel_range_g}")

    gyro_bits, gyro_lsb = MPU6050_GYRO_RANGES[gyro_range_dps]
    accel_bits, accel_lsb = MPU6050_ACCEL_RANGES[accel_range_g]

    dev.write_byte(MPU6050_REG_PWR_MGMT_1, 0x01)
    time.sleep(0.05)
    dev.write_byte(MPU6050_REG_CONFIG, dlpf_cfg & 0x07)
    div = max(0, min(255, int(round(1000.0 / max(1, sample_rate_hz))) - 1))
    dev.write_byte(MPU6050_REG_SMPLRT_DIV, div)
    dev.write_byte(MPU6050_REG_GYRO_CONFIG, gyro_bits)
    dev.write_byte(MPU6050_REG_ACCEL_CONFIG, accel_bits)

    who = dev.read_bytes(MPU6050_REG_WHO_AM_I, 1)[0]
    return gyro_lsb, accel_lsb, who


def mpu6050_read_raw(dev: I2CDevice):
    raw = dev.read_bytes(MPU6050_REG_ACCEL_XOUT_H, 14)
    ax, ay, az, temp, gx, gy, gz = struct.unpack(">hhhhhhh", raw)
    return (ax, ay, az), (gx, gy, gz), temp


HIWONDER_REG_ADC_BAT = 0
HIWONDER_REG_MOTOR_TYPE = 20
HIWONDER_REG_ENCODER_POLARITY = 21
HIWONDER_REG_FIXED_PWM = 31
HIWONDER_REG_FIXED_SPEED = 51
HIWONDER_REG_ENCODER_TOTAL = 60


def hiwonder_init(dev: I2CDevice, motor_type: int = 3, encoder_polarity: int = 0) -> None:
    dev.write_byte(HIWONDER_REG_MOTOR_TYPE, motor_type)
    time.sleep(0.01)
    dev.write_byte(HIWONDER_REG_ENCODER_POLARITY, encoder_polarity)
    time.sleep(0.01)


def hiwonder_read_encoders(dev: I2CDevice):
    raw = dev.read_bytes(HIWONDER_REG_ENCODER_TOTAL, 16)
    return struct.unpack("<iiii", raw)


def hiwonder_set_speed(dev: I2CDevice, speeds) -> None:
    vals = [max(-127, min(127, int(round(v)))) for v in speeds]
    dev.write_bytes(HIWONDER_REG_FIXED_SPEED, struct.pack("<bbbb", *vals))


def hiwonder_set_pwm(dev: I2CDevice, duties) -> None:
    vals = [max(-100, min(100, int(round(d)))) for d in duties]
    dev.write_bytes(HIWONDER_REG_FIXED_PWM, struct.pack("<bbbb", *vals))
