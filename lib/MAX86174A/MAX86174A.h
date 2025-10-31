#define MAX86174_ADDRESS 0xD4 >> 1 // I2C Address, D4 when afesel is low, D6 if high

#define I2C_SPEED_STANDARD 100000
#define I2C_SPEED_FAST 400000

#define MAX86174_PARTID_REG 0xFF
#define MAX_86174_EXPECTEDPARTID 0x40


// Status
#define MAX86174_STATUS_1 0x00
// For Status 1 Register
#define MAX86174_BM_PWR_RDY 0b00000001
#define MAX86174_BM_THRESHOLD_1_HILO 0b00000010
#define MAX86174_BM_THRESHOLD_2_HILO 0b00000100
#define MAX86174_BM_EXP_OVF 0b00001000
#define MAX86174_BM_ALC_OVF 0b00010000
#define MAX86174_BM_FIFO_DATA_RDY 0b00100000
#define MAX86174_BM_FRAME_RDY 0b01000000
#define MAX86174_BM_A_FULL 0b10000000

#define MAX86174_STATUS_2 0x01
// For Status 2 Register
#define MAX86174_BM_LED1_COMB 0b00000001
#define MAX86174_BM_LED2_COMB 0b00000010
#define MAX86174_BM_LED3_COMB 0b00000100
#define MAX86174_BM_LED4_COMB 0b00001000
#define MAX86174_BM_INVALID_CFG 0b10000000

// FIFO
#define MAX86174_FIFO_WRITE_PTR 0x03
#define MAX86174_FIFO_READ_PTR 0x04
#define MAX86174_FIFO_COUNTER_1 0x05
#define MAX86174_FIFO_COUNTER_2 0x06
#define MAX86174_FIFO_DATA 0x07
#define MAX86174_FIFO_CONFIG_1 0x08
#define MAX86174_FIFO_CONFIG_2 0x09
// For FIFO Config 2
#define MAX86174_BM_FIFO_RO 0b00000010
#define MAX86174_BM_A_FULL_TYPE 0b00000100
#define MAX86174_BM_FIFO_STAT_CLEAR 0b00001000
#define MAX86174_BM_FIFO_FLUSH 0b00010000
#define MAX86174_BM_FIFO_MARK 0b00100000
// System Control
#define MAX86174_SYSTEM_SYNC 0x10

#define MAX86174_SYSTEM_CONFIG_1 0x11
// For MEAS(1-6) Config 1
#define MAX86174_BM_MEAS_AVER 0b00000111
#define MAX86174_BM_MEAS_TINT 0b00011000
#define MAX86174_BM_MEAS_PDSEL 0b11000000


// For System Config 1
#define MAX86174_BM_RESET 0b00000001
#define MAX86174_BM_SHDN 0b00000010
#define MAX86174_BM_PPG1_PWRDN 0b00000100
#define MAX86174_BM_PPG2_PWRDN 0b00001000
#define MAX86174_BM_SYNC_MODE 0b00110000
#define MAX86174_BM_DISABLE_I2C 0b10000000

#define MAX86174_SYSTEM_CONFIG_2 0x12
// For System Config 2 Register
#define MAX86174_BM_MEAS1_EN 0b00000001
#define MAX86174_BM_MEAS2_EN 0b00000010
#define MAX86174_BM_MEAS3_EN 0b00000100
#define MAX86174_BM_MEAS4_EN 0b00001000
#define MAX86174_BM_MEAS5_EN 0b00010000
#define MAX86174_BM_MEAS6_EN 0b00100000

// For MEAS Config 2
#define MAX86174_BM_MEAS_PPG1_ADC_RGE 0b00000011
#define MAX86174_BM_MEAS_PPG2_ADC_RGE 0b00001100
#define MAX86174_BM_MEAS_LED_RGE 0b00110000
#define MAX86174_BM_MEAS_FILT_SEL 0b01000000
#define MAX86174_BM_MEAS_SINC3_SEL 0b10000000
// For MEAS Config 3
#define MAX86174_BM_MEAS_LED_SETLNG 0b00011000
#define MAX86174_BM_MEAS_PD_SETLNG 0b11100000
// For MEAS Config 4
#define MAX86174_BM_MEAS_PPG1_DACOFF 0b00000111
#define MAX86174_BM_MEAS_PPG2_DACOFF 0b01110000

// For MEAS_SEL Registers
#define MAX86174_BM_MEAS_AMB 0b01000000
#define MAX86174_BM_MEAS_DRVA 0b00000011
#define MAX86174_BM_MEAS_DRVB 0b00001100

// For System Config 2 Register
#define MAX86174_BM_MEAS1_EN 0b00000001
#define MAX86174_BM_MEAS2_EN 0b00000010
#define MAX86174_BM_MEAS3_EN 0b00000100
#define MAX86174_BM_MEAS4_EN 0b00001000
#define MAX86174_BM_MEAS5_EN 0b00010000
#define MAX86174_BM_MEAS6_EN 0b00100000

// For MEAS(1-6) Config 1
#define MAX86174_BM_MEAS_AVER 0b00000111
#define MAX86174_BM_MEAS_TINT 0b00011000
#define MAX86174_BM_MEAS_PDSEL 0b11000000



#define MAX86174_SYSTEM_CONFIG_3 0x13
// For System Config 3
#define MAX86174_BM_MEAS1_CONFIG_SEL 0b00000001
#define MAX86174_BM_COLLECT_RAW_DATA 0b00000010
#define MAX86174_BM_PROX_AUTO 0b00000100
#define MAX86174_BM_PROX_DATA_EN 0b00001000
#define MAX86174_BM_ALC_DISABLE 0b00010000

#define MAX86174_PPG_FILTER_SETUP 0x14
#define MAX86174_PD_BIAS 0x15
#define MAX86174_PIN_FUNC_CONFIG 0x16
#define MAX86174_OUTPUT_PIN_CONFIG 0x17
#define MAX86174_I2C_BROADCAST_ADDR 0x18
// PPG Frame Rate Clock
#define MAX86174_FR_CLK_FRQ_SEL 0x1A
#define MAX86174_FR_CLK_DIVIDE_MSB 0x1B
#define MAX86174_FR_CLK_DIVIDE_LSB 0x1C
// PPG MEAS1 Setup
#define MAX86174_MEAS1_SEL 0x20
#define MAX86174_MEAS1_CONFIG_1 0x21
#define MAX86174_MEAS1_CONFIG_2 0x22
#define MAX86174_MEAS1_CONFIG_3 0x23
#define MAX86174_MEAS1_CONFIG_4 0x24
#define MAX86174_MEAS1_LEDA_CURRENT 0x25
#define MAX86174_MEAS1_LEDB_CURRENT 0x26
// PPG MEAS2 SETUP
#define MAX86174_MEAS2_SEL 0x28
#define MAX86174_MEAS2_CONFIG_1 0x29
#define MAX86174_MEAS2_CONFIG_2 0x2A
#define MAX86174_MEAS2_CONFIG_3 0x2B
#define MAX86174_MEAS2_CONFIG_4 0x2C
#define MAX86174_MEAS2_LEDA_CURRENT 0x2D
#define MAX86174_MEAS2_LEDB_CURRENT 0x2E
// PPG MEAS3 SETUP
#define MAX86174_MEAS3_SEL 0x30
#define MAX86174_MEAS3_CONFIG_1 0x31
#define MAX86174_MEAS3_CONFIG_2 0x32
#define MAX86174_MEAS3_CONFIG_3 0x33
#define MAX86174_MEAS3_CONFIG_4 0x34
#define MAX86174_MEAS3_LEDA_CURRENT 0x35
#define MAX86174_MEAS3_LEDB_CURRENT 0x36
// PPG MEAS4 SETUP
#define MAX86174_MEAS4_SEL 0x38
#define MAX86174_MEAS4_CONFIG_1 0x39
#define MAX86174_MEAS4_CONFIG_2 0x3A
#define MAX86174_MEAS4_CONFIG_3 0x3B
#define MAX86174_MEAS4_CONFIG_4 0x3C
#define MAX86174_MEAS4_LEDA_CURRENT 0x3D
#define MAX86174_MEAS4_LEDB_CURRENT 0x3E
// PPG MEAS5 SETUP
#define MAX86174_MEAS5_SEL 0x40
#define MAX86174_MEAS5_CONFIG_1 0x41
#define MAX86174_MEAS5_CONFIG_2 0x42
#define MAX86174_MEAS5_CONFIG_3 0x43
#define MAX86174_MEAS5_CONFIG_4 0x44
#define MAX86174_MEAS5_LEDA_CURRENT 0x45
#define MAX86174_MEAS5_LEDB_CURRENT 0x46
// PPG MEAS6 SETUP
#define MAX86174_MEAS6_SEL 0x48
#define MAX86174_MEAS6_CONFIG_1 0x49
#define MAX86174_MEAS6_CONFIG_2 0x4A
#define MAX86174_MEAS6_CONFIG_3 0x4B
#define MAX86174_MEAS6_CONFIG_4 0x4C
#define MAX86174_MEAS6_LEDA_CURRENT 0x4D
#define MAX86174_MEAS6_LEDB_CURRENT 0x4E
// PPG Threshold Interrupts
#define MAX86174_THRESHOLD_MEAS_SEL 0x50
#define MAX86174_THRESHOLD_HYST 0x51
#define MAX86174_PPG_HI_THRESHOLD1 0x52
#define MAX86174_PPG_LO_THRESHOLD1 0x53
#define MAX86174_PPG_HI_THRESHOLD2 0x54
#define MAX86174_PPG_LO_THRESHOLD2 0x55


#define MAX86174_INTERRUPT_ENABLE_2 0x59
#define MAX86174_INVALID_CFG_EN 0b10000000
#define MAX86174_LED4_COMPB_EN 0b00001000
#define MAX86174_LED3_COMPB_EN 0b00000100
#define MAX86174_LED2_COMPB_EN 0b00000010
#define MAX86174_LED1_COMPB_EN 0b00000001

typedef enum
{
  MAX86174_TAG_MEAS1_PPG1 = 0x00,
  MAX86174_TAG_MEAS2_PPG1 = 0x10,
  MAX86174_TAG_MEAS3_PPG1 = 0x20,
  MAX86174_TAG_MEAS4_PPG1 = 0x30,
  MAX86174_TAG_MEAS5_PPG1 = 0x40,
  MAX86174_TAG_MEAS6_PPG1 = 0x50,
  MAX86174_TAG_MEAS1_PPG2 = 0x60,
  MAX86174_TAG_MEAS2_PPG2 = 0x70,
  MAX86174_TAG_MEAS3_PPG2 = 0x80,
  MAX86174_TAG_MEAS4_PPG2 = 0x90,
  MAX86174_TAG_MEAS5_PPG2 = 0xA0,
  MAX86174_TAG_MEAS6_PPG2 = 0xB0,
  MAX86174_TAG_PPG_DARK = 0xC0,
  MAX86174_TAG_PPG_ALC_OVF = 0xD0,
  MAX86174_TAG_PPG_EXP_OVF = 0xE0,
  MAX86174_TAG_MARK_INVALID = 0xF0
}  MAX86174_TAG;

#include <SPI.h>
#include <Wire.h>
#include <deque>
#include <Arduino.h>

#define MAX_DEBUG true

struct ppg_sample {
    int32_t val;
    uint8_t tag;
} ;

class MAX86174
{

public:
    MAX86174(uint8_t, uint8_t);
    boolean begin(TwoWire &wirePort = Wire, uint32_t i2cSpeed = I2C_SPEED_STANDARD);
    void setup();
    uint8_t status();
    boolean checkValidConfig();
    void readSamples();
    void printConfig();

    uint16_t check();
    std::deque<ppg_sample> samples;

private:
    uint8_t i2c_en_pin;
    uint8_t afesel_pin;
    TwoWire *_i2cPort; // The generic connection to user's chosen I2C hardware
    uint8_t _i2caddr;
    uint8_t readPartID();
    uint8_t readRegister8(uint8_t address, uint8_t reg);
    void writeRegister8(uint8_t address, uint8_t reg, uint8_t value);
    byte getReadPointer();
    byte getWritePointer();
    int num_active_channels = 1;
};

bool MAX86174::begin(TwoWire &wirePort, uint32_t i2cSpeed)
{
    pinMode(i2c_en_pin, OUTPUT);
    digitalWrite(i2c_en_pin, HIGH);

    pinMode(afesel_pin, OUTPUT);
    digitalWrite(afesel_pin, LOW); // Allows user to choose address of the heckin thingamadoodle

    _i2cPort = &Wire; // Grab which port the user wants us to use

    _i2cPort->begin();
    _i2cPort->setClock(i2cSpeed);

    _i2caddr = MAX86174_ADDRESS;

    // Step 1: Initial Communication and Verification
    // Check that a MAX86150 is connected
    auto pid = readPartID();
    if (MAX_DEBUG)
    {
        Serial.printf("Part ID Returned: %d\n", pid);
    }
    if (pid != MAX_86174_EXPECTEDPARTID)
    {

        // Error -- Part ID read from MAX86174 does not match expected part ID.
        // This may mean there is a physical connectivity problem (broken wire, unpowered, etc).
        return false;
    }
    return true;
}

uint8_t MAX86174::readPartID()
{
    return readRegister8(_i2caddr, MAX86174_PARTID_REG);
}

MAX86174::MAX86174(uint8_t i2cen, uint8_t afesel)
{
    i2c_en_pin = i2cen;
    afesel_pin = afesel;
}

void MAX86174::setup()
{

    // writeRegister8(_i2caddr, MAX86174_FR_CLK_FRQ_SEL, 0);
    // writeRegister8(_i2caddr, MAX86174_FR_CLK_DIVIDE_MSB, 0x7f);
    // writeRegister8(_i2caddr, MAX86174_FR_CLK_DIVIDE_LSB, 0xff);
    // MAX86174_BM_MEAS_AVER
    delay(10);
    // LED 0 corresponds to LED 1 on the current board
    // LED 1 Corresponds to LED 2 on the current board ...
    // writeRegister8(_i2caddr, MAX86174_SYSTEM_CONFIG_1, MAX86174_BM_PPG2_PWRDN);
    writeRegister8(_i2caddr, MAX86174_SYSTEM_CONFIG_1, 1); // Reset Device
    delay(10);

    // CONFIG- AMBIENT (3V3 direct powered LED)
    // writeRegister8(_i2caddr, MAX86174_SYSTEM_CONFIG_2, MAX86174_BM_MEAS1_EN ); // Enable Measurement 1
    // writeRegister8(_i2caddr, MAX86174_SYSTEM_CONFIG_3, MAX86174_BM_ALC_DISABLE);
    // writeRegister8(_i2caddr, MAX86174_MEAS1_SEL,  MAX86174_BM_MEAS_AMB); // AMB = 0, DRVa = 0
    // writeRegister8(_i2caddr, MAX86174_MEAS1_CONFIG_1, (0x2 << 6) + MAX86174_BM_MEAS_TINT + 2); // Both Photodiodes, max integration time, avg 4
    // writeRegister8(_i2caddr, MAX86174_MEAS1_CONFIG_2, (1 << 4) + (3 <<2)  +3); // Range (RGE)
    // writeRegister8(_i2caddr, MAX86174_MEAS1_CONFIG_3, MAX86174_BM_MEAS_PD_SETLNG + MAX86174_BM_MEAS_LED_SETLNG); // MIN Settling time, PD/LED 
    // writeRegister8(_i2caddr, MAX86174_MEAS1_LEDA_CURRENT,  00); // 25 Milliamps with range set to 1 (AND THIS TO 100)
    // writeRegister8(_i2caddr, MAX86174_MEAS1_LEDB_CURRENT, 00);

    // CONFIG- LED Enable (Header LED) (BOARD 1)
    // writeRegister8(_i2caddr, MAX86174_SYSTEM_CONFIG_2, MAX86174_BM_MEAS1_EN ); // Enable Measurement 1
    // writeRegister8(_i2caddr, MAX86174_MEAS1_SEL,  (2<<2) + 3); // AMB = 0, DRVa = 0
    // writeRegister8(_i2caddr, MAX86174_MEAS1_CONFIG_1, (0x2 << 6) + MAX86174_BM_MEAS_TINT + 2); // Both Photodiodes, max integration time, avg 4
    // writeRegister8(_i2caddr, MAX86174_MEAS1_CONFIG_2, (1 << 4) + (3 <<2)  +3); // Range (RGE)
    // writeRegister8(_i2caddr, MAX86174_MEAS1_CONFIG_3, MAX86174_BM_MEAS_PD_SETLNG + MAX86174_BM_MEAS_LED_SETLNG); // MIN Settling time, PD/LED 
    // writeRegister8(_i2caddr, MAX86174_MEAS1_LEDA_CURRENT,  100); // 25 Milliamps with range set to 1 (AND THIS TO 100)
    // writeRegister8(_i2caddr, MAX86174_MEAS1_LEDB_CURRENT, 100);

    // CONFIG- LED Enable (Header LED) (BOARD 2)
    writeRegister8(_i2caddr, MAX86174_SYSTEM_CONFIG_2, MAX86174_BM_MEAS1_EN  + MAX86174_BM_MEAS2_EN); // Enable Measurement 1
    // writeRegister8(_i2caddr, MAX86174_SYSTEM_CONFIG_3, MAX86174_BM_ALC_DISABLE);
    writeRegister8(_i2caddr, MAX86174_MEAS1_SEL,  (0<<2) + 1); // AMB = 0, DRVa = 0
    writeRegister8(_i2caddr, MAX86174_MEAS1_CONFIG_1, (0x2 << 6) + MAX86174_BM_MEAS_TINT + 2); // Both Photodiodes, max integration time, avg 4
    writeRegister8(_i2caddr, MAX86174_MEAS1_CONFIG_2, (1 << 4) + (3 <<2)  +3); // Range (RGE)
    writeRegister8(_i2caddr, MAX86174_MEAS1_CONFIG_3, MAX86174_BM_MEAS_PD_SETLNG + MAX86174_BM_MEAS_LED_SETLNG); // MIN Settling time, PD/LED 
    writeRegister8(_i2caddr, MAX86174_MEAS1_LEDA_CURRENT,  100); // 25 Milliamps with range set to 1 (AND THIS TO 100)
    writeRegister8(_i2caddr, MAX86174_MEAS1_LEDB_CURRENT, 100);

    writeRegister8(_i2caddr, MAX86174_MEAS2_SEL,  (0<<2) + 1); // AMB = 0, DRVa = 0
    writeRegister8(_i2caddr, MAX86174_MEAS2_CONFIG_1, (0x1 << 6) + MAX86174_BM_MEAS_TINT + 2); // Both Photodiodes, max integration time, avg 4
    writeRegister8(_i2caddr, MAX86174_MEAS2_CONFIG_2, (1 << 4) + (3 <<2)  +3); // Range (RGE)
    writeRegister8(_i2caddr, MAX86174_MEAS2_CONFIG_3, MAX86174_BM_MEAS_PD_SETLNG + MAX86174_BM_MEAS_LED_SETLNG); // MIN Settling time, PD/LED 
    writeRegister8(_i2caddr, MAX86174_MEAS2_LEDA_CURRENT,  100); // 25 Milliamps with range set to 1 (AND THIS TO 100)
    writeRegister8(_i2caddr, MAX86174_MEAS2_LEDB_CURRENT, 100);




    // writeRegister8(_i2caddr, MAX86174_SYSTEM_CONFIG_3, MAX86174_BM_ALC_DISABLE); // Disable Ambient light cancellation.
    writeRegister8(_i2caddr, MAX86174_FIFO_CONFIG_2, MAX86174_BM_FIFO_FLUSH);

}
void MAX86174::printConfig() {
    auto sys_cfg_1 = readRegister8(_i2caddr, MAX86174_SYSTEM_CONFIG_1);
    auto sys_cfg_2 = readRegister8(_i2caddr, MAX86174_SYSTEM_CONFIG_2);
    auto sys_cfg_3 = readRegister8(_i2caddr, MAX86174_SYSTEM_CONFIG_3);
    auto meas1_sel = readRegister8(_i2caddr, MAX86174_MEAS1_SEL);
    auto meas1_cfg1= readRegister8(_i2caddr, MAX86174_MEAS1_CONFIG_1);
    auto meas1_cfg2= readRegister8(_i2caddr, MAX86174_MEAS1_CONFIG_2);
    auto meas1_cfg3= readRegister8(_i2caddr, MAX86174_MEAS1_CONFIG_3);
    auto meas1_cfg4= readRegister8(_i2caddr, MAX86174_MEAS1_CONFIG_4);
    // auto meas1_cfg4= readRegister8(_i2caddr, MAX86174_MEAS1_SEL);
    Serial.println("-----------------------------------");
    Serial.printf("scfg1:0x%x\n", sys_cfg_1);
    Serial.printf("scfg2:0x%x\n", sys_cfg_2);
    Serial.printf("scfg3:0x%x\n", sys_cfg_3);
    Serial.printf("m1sel:0x%x\n", meas1_sel);
    Serial.printf("m1cg1:0x%x\n", meas1_cfg1);
    Serial.printf("m1cg2:0x%x\n", meas1_cfg2);
    Serial.printf("m1cg3:0x%x\n", meas1_cfg3);
    Serial.printf("m1cg4:0x%x\n", meas1_cfg4);
    Serial.println("-----------------------------------");


    
    
}

uint8_t MAX86174::status() {
    auto status1 = readRegister8(_i2caddr, MAX86174_STATUS_1);
    auto status2 = readRegister8(_i2caddr, MAX86174_STATUS_2);
    if (MAX_DEBUG) Serial.printf("Status Reg 1: 0x%x, Status Reg 2: 0x%x\n", status1, status2);
    return status1;
}

uint16_t MAX86174::check() {
    byte readPointer = getReadPointer();
    byte writePointer = getWritePointer();
    
    // Serial.println("CHECK");
    // Serial.printf("%d, %d, Pointers! Yay!\n", readPointer, writePointer);

    int numberOfSamples = 0;

    //Do we have new data?
  if (readPointer != writePointer)
  {
    //Calculate the number of readings we need to get from sensor
    numberOfSamples = writePointer - readPointer;
    if (numberOfSamples < 0) numberOfSamples += 256; //Wrap condition

    //We now have the number of readings, now calc bytes to read
    //For this example we are just doing Red and IR (3 bytes each)
    int bytesLeftToRead = numberOfSamples * num_active_channels * 3;

    //Get ready to read a burst of data from the FIFO register
    _i2cPort->beginTransmission(_i2caddr);
    _i2cPort->write(MAX86174_FIFO_DATA);
    _i2cPort->endTransmission();

    //We may need to read as many as 288 bytes so we read in blocks no larger than I2C_BUFFER_LENGTH
    //I2C_BUFFER_LENGTH changes based on the platform. 64 bytes for SAMD21, 32 bytes for Uno.
    //Wire.requestFrom() is limited to BUFFER_LENGTH which is 32 on the Uno
    while (bytesLeftToRead > 0)
    {
      int toGet = bytesLeftToRead;
      if (toGet > I2C_BUFFER_LENGTH)
      {
        //If toGet is 32 this is bad because we read 6 bytes (Red+IR * 3 = 6) at a time
        //32 % 6 = 2 left over. We don't want to request 32 bytes, we want to request 30.
        //32 % 9 (Red+IR+GREEN) = 5 left over. We want to request 27.

        toGet = I2C_BUFFER_LENGTH - (I2C_BUFFER_LENGTH % (num_active_channels * 3)); //Trim toGet to be a multiple of the samples we need to read
      }

      bytesLeftToRead -= toGet;

      //Request toGet number of bytes from sensor
      _i2cPort->requestFrom(_i2caddr, toGet);

      while (toGet > 0)
      {
        // sense.head++; //Advance the head of the storage struct
        // sense.head %= STORAGE_SIZE; //Wrap condition

        byte temp[sizeof(int32_t)]; //Array of 4 bytes that we will convert into long
        int32_t tempLong;
        uint8_t tempTag;

        //Burst read three bytes - RED
        temp[3] = 0;
        temp[2] = _i2cPort->read();
        temp[1] = _i2cPort->read();
        temp[0] = _i2cPort->read();

        //Convert array to long
        memcpy(&tempLong, temp, sizeof(tempLong));
        // Extract Tag
        tempTag = temp[2] & 0xF0;

        tempLong &= 0x000FFFFF; //Zero out all but 20 bits // Future elijah needs to not discard the tag
        if ((tempLong & 0x00080000) != 0) tempLong |= 0xFFF00000;


        ppg_sample current_sample;
        current_sample.val = tempLong;
        current_sample.tag = tempTag;

        if (tempTag != MAX86174_TAG_MARK_INVALID)
        samples.push_back(current_sample);

        // if (activeDevices > 1)
        // {
        //   //Burst read three more bytes - IR
        //   temp[3] = 0;
        //   temp[2] = _i2cPort->read();
        //   temp[1] = _i2cPort->read();
        //   temp[0] = _i2cPort->read();

        //   //Convert array to long
        //   memcpy(&tempLong, temp, sizeof(tempLong));
		// 			//Serial.println(tempLong);
		// 		  tempLong &= 0x7FFFF; //Zero out all but 18 bits

		// 		  sense.IR[sense.head] = tempLong;
        // }

        // if (activeDevices > 2)
        // {
        //   //Burst read three more bytes - ECG
		// 			int32_t tempLongSigned;

        //   temp[3] = 0;
        //   temp[2] = _i2cPort->read();
        //   temp[1] = _i2cPort->read();
        //   temp[0] = _i2cPort->read();
		// 			//Serial.println(tempLong);
        //   //Convert array to long
        //   memcpy(&tempLongSigned, temp, sizeof(tempLongSigned));

		//   		//tempLong &= 0x3FFFF; //Zero out all but 18 bits

        //   sense.ecg[sense.head] = tempLongSigned;
        // }

        toGet -= num_active_channels * 3;
      }
    } //End while (bytesLeftToRead > 0)
  } //End readPtr != writePtr
  return (numberOfSamples); //Let the world know how much new data we found
}

boolean MAX86174::checkValidConfig() {
    auto status = readRegister8(_i2caddr, MAX86174_STATUS_2);
    if (MAX_DEBUG) Serial.printf("Status Reg 2: %x\n", status);
    if ((status & MAX86174_BM_INVALID_CFG) != 0) {
        return false;
    } else return true;
}

void MAX86174::readSamples() {
    auto b1 = readRegister8(_i2caddr, MAX86174_FIFO_READ_PTR);
    auto b2 = readRegister8(_i2caddr, MAX86174_FIFO_READ_PTR);
    auto b3 = readRegister8(_i2caddr, MAX86174_FIFO_READ_PTR);

    int32_t val = ((b1 << 16 ) + (b2 << 8) + b3) & (0x000FFFFF) ;
    // sample[0] = val;
}

byte MAX86174::getReadPointer() {
    return (readRegister8(_i2caddr, MAX86174_FIFO_READ_PTR));
}
byte MAX86174::getWritePointer() {
    return (readRegister8(_i2caddr, MAX86174_FIFO_WRITE_PTR));
}


uint8_t MAX86174::readRegister8(uint8_t address, uint8_t reg)
{

    uint8_t tempData = 0;
    _i2cPort->beginTransmission(address);
    _i2cPort->write(reg);
    _i2cPort->endTransmission(false);

    _i2cPort->requestFrom((uint8_t)address, (uint8_t)1); // Request 1 byte
    if (_i2cPort->available())
    {

        return (_i2cPort->read());
    }
    return (0); // Fail
}

void MAX86174::writeRegister8(uint8_t address, uint8_t reg, uint8_t value)
{
    _i2cPort->beginTransmission(address);
    _i2cPort->write(reg);
    _i2cPort->write(value);
    _i2cPort->endTransmission();
}



