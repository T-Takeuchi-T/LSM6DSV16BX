/*
 * This example shows how to read quaternion values from LSM6DSV16BX
 * using specified SDA and SCL pins.
 * Note: Pin definitions and I2C initialization may vary across platforms.
 */

#include <LSM6DSV16BXSensor.h>

#define SDA_PIN 5
#define SCL_PIN 6

#define ALGO_FREQ  120U /* Algorithm frequency 120Hz */
#define ALGO_PERIOD  (1000U / ALGO_FREQ) /* Algorithm period [ms] */
unsigned long startTime, elapsedTime;

// Create TwoWire instance or use global Wire
#if defined(ARDUINO_ARCH_STM32)
  // On STM32, we can use the TwoWire constructor with pins as per library docs
  TwoWire dev_i2c(SDA_PIN, SCL_PIN);
  LSM6DSV16BXSensor AccGyr(&dev_i2c, LSM6DSV16BX_I2C_ADD_L);
#elif defined(ESP8266) || defined(ESP32)
  // On ESP32/ESP8266, we use the global Wire instance but initialize with pins
  // We pass &Wire to the sensor constructor
  LSM6DSV16BXSensor AccGyr(&Wire, LSM6DSV16BX_I2C_ADD_L);
#else
  // On other platforms (AVR, etc), we assume default Wire instance
  LSM6DSV16BXSensor AccGyr(&Wire, LSM6DSV16BX_I2C_ADD_L);
#endif

uint8_t status = 0;
uint8_t tag = 0;
float quaternions[4] = {0};

void setup()
{
  Serial.begin(115200);
  while (!Serial) yield();

  // Initialize I2C bus
  #if defined(ARDUINO_ARCH_STM32)
    dev_i2c.begin();
  #elif defined(ESP8266) || defined(ESP32)
    Wire.begin(SDA_PIN, SCL_PIN);
  #else
    Wire.begin();
    Serial.println("Warning: Default I2C pins used unless modified in variant. ensure SDA/SCL are correct.");
  #endif

  // Initialize LSM6DSV16BX.
  AccGyr.begin();
  AccGyr.Enable_X();
  AccGyr.Enable_G();

  // Enable Sensor Fusion
  status |= AccGyr.Enable_Sensor_Fusion();
  status |= AccGyr.Set_X_FS(4);
  status |= AccGyr.Set_G_FS(2000);
  status |= AccGyr.Set_X_ODR(120.0f);
  status |= AccGyr.Set_G_ODR(120.0f);
  status |= AccGyr.Set_SFLP_ODR(120.0f);
  status |= AccGyr.Enable_Rotation_Vector();
  status |= AccGyr.FIFO_Set_Mode(LSM6DSV16BX_STREAM_MODE);

  if (status != LSM6DSV16BX_OK) {
    Serial.println("LSM6DSV16BX Sensor failed to init/configure");
    while (1);
  }
  Serial.println("LSM6DSV16BX Quaternion Read Demo");
}

void loop()
{
  uint16_t fifo_samples;
  // Get start time of loop cycle
  startTime = millis();

  // Check the number of samples inside FIFO
  if (AccGyr.FIFO_Get_Num_Samples(&fifo_samples) != LSM6DSV16BX_OK) {
    Serial.println("LSM6DSV16BX Sensor failed to get number of samples inside FIFO");
    return;
  }

  // Read the FIFO if there is one stored sample
  if (fifo_samples > 0) {
    for (int i = 0; i < fifo_samples; i++) {
      AccGyr.FIFO_Get_Tag(&tag);
      if (tag == 0x13u) { // 0x13 is Rotation Vector tag
        AccGyr.FIFO_Get_Rotation_Vector(&quaternions[0]);

        // Print Quaternion data (x, y, z, w)
        Serial.print("Quaternion: ");
        Serial.print(quaternions[0], 4);
        Serial.print(", ");
        Serial.print(quaternions[1], 4);
        Serial.print(", ");
        Serial.print(quaternions[2], 4);
        Serial.print(", ");
        Serial.println(quaternions[3], 4);

        // Compute the elapsed time within loop cycle and wait
        elapsedTime = millis() - startTime;

        if ((long)(ALGO_PERIOD - elapsedTime) > 0) {
          delay(ALGO_PERIOD - elapsedTime);
        }
      }
    }
  }
}
