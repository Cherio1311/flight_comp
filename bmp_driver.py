_REG_ID = 0xD0
_REG_RESET = 0xE0
_REG_CTRL_MEAS = 0xF4
_REG_CONFIG = 0xF5
_REG_CALIB_START = 0x88
_REG_PRESS_MSB = 0xF7
 
 
class BMP280:
    def __init__(self, i2c, address=0x76):
        self.i2c = i2c
        self.addr = address
 
        chip_id = self.i2c.readfrom_mem(self.addr, _REG_ID, 1)[0]
        if chip_id not in (0x58, 0x60):  # 0x58=BMP280, 0x60=BME280 (compatible temp/press regs)
            raise OSError("BMP280 not found (got chip id 0x%02x)" % chip_id)
 
        calib = self.i2c.readfrom_mem(self.addr, _REG_CALIB_START, 24)
        (self.dig_T1, self.dig_T2, self.dig_T3,
         self.dig_P1, self.dig_P2, self.dig_P3, self.dig_P4,
         self.dig_P5, self.dig_P6, self.dig_P7, self.dig_P8,
         self.dig_P9) = ustruct.unpack('<HhhHhhhhhhhh', calib)
 
        # osrs_t=x2 (010), osrs_p=x16 (101), mode=normal (11)
        self.i2c.writeto_mem(self.addr, _REG_CTRL_MEAS, bytes([0b01011011]))
        # standby 62.5ms, filter x4
        self.i2c.writeto_mem(self.addr, _REG_CONFIG, bytes([0b00100100]))
        self.t_fine = 0
 
    def _read_raw(self):
        data = self.i2c.readfrom_mem(self.addr, _REG_PRESS_MSB, 6)
        adc_p = (data[0] << 12) | (data[1] << 4) | (data[2] >> 4)
        adc_t = (data[3] << 12) | (data[4] << 4) | (data[5] >> 4)
        return adc_t, adc_p
 
    def _compensate_temp(self, adc_T):
        var1 = (((adc_T >> 3) - (self.dig_T1 << 1)) * self.dig_T2) >> 11
        var2 = (((((adc_T >> 4) - self.dig_T1) *
                  ((adc_T >> 4) - self.dig_T1)) >> 12) * self.dig_T3) >> 14
        self.t_fine = var1 + var2
        T = (self.t_fine * 5 + 128) >> 8
        return T / 100.0
 
    def _compensate_pressure(self, adc_P):
        var1 = self.t_fine - 128000
        var2 = var1 * var1 * self.dig_P6
        var2 = var2 + ((var1 * self.dig_P5) << 17)
        var2 = var2 + (self.dig_P4 << 35)
        var1 = ((var1 * var1 * self.dig_P3) >> 8) + ((var1 * self.dig_P2) << 12)
        var1 = (((1 << 47) + var1) * self.dig_P1) >> 33
        if var1 == 0:
            return 0.0
        p = 1048576 - adc_P
        p = (((p << 31) - var2) * 3125) // var1
        var1 = (self.dig_P9 * (p >> 13) * (p >> 13)) >> 25
        var2 = (self.dig_P8 * p) >> 19
        p = ((p + var1 + var2) >> 8) + (self.dig_P7 << 4)
        return (p / 256.0) / 100.0  # hPa
 
    def read(self):
        """Returns (temperature_C, pressure_hPa)."""
        adc_t, adc_p = self._read_raw()
        temp = self._compensate_temp(adc_t)
        pressure = self._compensate_pressure(adc_p)
        return temp, pressure
 
    def altitude(self, pressure_hpa, sea_level_hpa=1013.25):
        return 44330.0 * (1.0 - (pressure_hpa / sea_level_hpa) ** (1.0 / 5.255))
 