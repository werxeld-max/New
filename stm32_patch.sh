#!/bin/bash
# Apply pin mappings and core changes
sed -i 's/#define TFT_SCK         8/#define TFT_SCK         PA5/' src/main.cpp
sed -i 's/#define TFT_MOSI        9/#define TFT_MOSI        PA7/' src/main.cpp
sed -i 's/#define TFT_CS         10/#define TFT_CS          PB0/' src/main.cpp
sed -i 's/#define TFT_DC         11/#define TFT_DC          PB1/' src/main.cpp
sed -i 's/#define TFT_RST        12/#define TFT_RST         PB10/' src/main.cpp
sed -i 's/#define IBUTTON_PIN    13/#define IBUTTON_PIN     PB6/' src/main.cpp
sed -i 's/#define BTN_READ       14/#define BTN_READ        PC8/' src/main.cpp
sed -i 's/#define BTN_MODE       15/#define BTN_MODE        PC9/' src/main.cpp
sed -i 's/#define BTN_BACK       16/#define BTN_BACK        PC10/' src/main.cpp
sed -i 's/#define CYFRAL_ADC_GPIO 4/#define CYFRAL_ADC_GPIO PC0/' src/main.cpp
sed -i 's/#define WRITE_DATA_PIN  5/#define WRITE_DATA_PIN  PA8/' src/main.cpp

# add new pins
sed -i '/#define RGB_PIN/a \
#define MUX_A0           PB12\
#define MUX_A1           PB13\
#define MUX_A2           PB14\
#define MUX_EN           PB15\
#define BOOST_EN         PC11\
#define BOOST_VSEL       PC12' src/main.cpp

# remove ESP headers, add STM32 ones (STM32 HAL not strictly needed if we just use analogRead/Arduino API, but we need fast DMA for ADC. Let's see if we can use standard STM32duino HAL)
sed -i '/#include "esp_adc\/adc_continuous.h"/d' src/main.cpp
sed -i '/#include "esp_err.h"/d' src/main.cpp
sed -i '/#include "soc\/soc_caps.h"/d' src/main.cpp
sed -i '/#include "esp_timer.h"/d' src/main.cpp

# replace SPI init
sed -i 's/SPIClass tftSPI(FSPI);/SPIClass tftSPI(TFT_MOSI, NC, TFT_SCK);/' src/main.cpp
sed -i 's/tftSPI.begin(TFT_SCK, -1, TFT_MOSI, TFT_CS);/tftSPI.begin();/' src/main.cpp
