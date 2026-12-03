void I2C3Update(void);
void I2C2Update(void);

uint16_t i2c2_register(uint8_t reg, uint8_t *handled);   // 20007: regs 201..221
void re_init_i2c3(void);

extern int I2C2TimerExpired;
extern int I2C3TimerExpired;

extern int I2C2XmitReset;
extern int I2C3XmitReset;
