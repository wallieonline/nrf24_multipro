#include <util/atomic.h>
#include <EEPROM.h>
#include "iface_nrf24l01.h"

// ##########################################
// #####   MultiProtocol nRF24L01 Tx   ######
// ##########################################
// #        by goebish on rcgroups          #
// #                                        #
// #   Parts of this project are derived    #
// #     from existing work, thanks to:     #
// #                                        #
// #   - PhracturedBlue for DeviationTX     #
// #   - victzh for XN297 emulation layer   #
// #   - Hasi for Arduino PPM decoder       #
// #   - hexfet, midelic, closedsink ...    #
// ##########################################
//
//
// This program is free software: you can redistribute it and/or modify
// it under the terms of the GNU General Public License as published by
// the Free Software Foundation, either version 3 of the License, or
// (at your option) any later version.
//
// This program is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
// GNU General Public License for more details.
//
// You should have received a copy of the GNU General Public License.
// If not, see <http://www.gnu.org/licenses/>.


// ############ Wiring ################
#define PPM_pin   2  // PPM in
//SPI Comm.pins with nRF24L01
#define MOSI_pin  11  // MOSI - D11
#define SCK_pin   13  // SCK  - D13
#define CS_pin    9   // CS   - D9  - originaly D10
#define CE_pin    10  // CE   - D10 - originaly D9
#define MISO_pin  12  // MISO - D12
#define VRX_IN_PIN A1 //
#define VRY_IN_PIN A2 //
#define ledPin    8   // LED  - D8

// SPI outputs
#define MOSI_on PORTB |= _BV(3)  // PB3
#define MOSI_off PORTB &= ~_BV(3)// PB3
#define SCK_on PORTB |= _BV(5)   // PB5
#define SCK_off PORTB &= ~_BV(5) // PB5
#define CS_on PORTB |= _BV(1)    // PB1 - originaly PB2
#define CS_off PORTB &= ~_BV(1)  // PB1 - originaly PB2
#define CE_on PORTB |= _BV(2)    // PB2 - originaly PB1
#define CE_off PORTB &= ~_BV(2)  // PB2 - originaly PB1
// SPI input
#define  MISO_on (PINB & _BV(4)) // PB4

#define RF_POWER TX_POWER_80mW 

//Assign CPPM and STICK channel order
#define CHANNELS 12 // number of channels in ppm stream, 12 ideally
enum chan_order {
    THROTTLE,
    AILERON,
    ELEVATOR,
    RUDDER,
    AUX1,  // (CH5)  led light, or 3 pos. rate on CX-10, H7, or inverted flight on H101
    AUX2,  // (CH6)  flip control
    AUX3,  // (CH7)  still camera (snapshot)
    AUX4,  // (CH8)  video camera
    AUX5,  // (CH9)  headless
    AUX6,  // (CH10) calibrate Y (V2x2), pitch trim (H7), RTH (Bayang, H20), 360deg flip mode (H8-3D, H22)
    AUX7,  // (CH11) calibrate X (V2x2), roll trim (H7), emergency stop (Bayang, Silverware)
    AUX8,  // (CH12) Reset / Rebind
};

uint8_t transmitterID[4];
uint8_t current_protocol;
uint8_t packet[32];
static bool reset=true;
static volatile bool gGotCppm = false;
//volatile boolean gGotCppm; //Used in ISR
volatile uint16_t gCppm[12]; //Used in ISR
//volatile static int gCppm[8]; //Used in ISR
static uint16_t ppm[12];
int gStick[8];
boolean gGotStick;

//Assign failsafe values and input settings
#define PPM_MIN 1000 //Same as RC_MIN
#define PPM_MID 1500 //Same as RC_NEUTRAL
#define PPM_MAX 2000 //Same as RC_MAX
#define PPM_MIN_COMMAND 1300
#define PPM_MAX_COMMAND 1700
#define GET_FLAG(ch, mask) (ppm[ch] > PPM_MAX_COMMAND ? mask : 0)
#define GET_FLAG_INV(ch, mask) (ppm[ch] < PPM_MIN_COMMAND ? mask : 0)

//Assign stick or cppm mode
#define MODE_FAILS 0
#define MODE_STICK 1 //Mode for two-axis analog stick on ESP32 ADC inputs
#define MODE_CPPM 2 //Mode for CPPM on PPM_pin input
uint8_t gMode = MODE_FAILS;

// supported protocols
enum {
    PROTO_V2X2 = 0,     // WLToys V2x2, JXD JD38x, JD39x, JJRC H6C, Yizhan Tarantula X6 ...
    PROTO_CG023,        // EAchine CG023, CG032, 3D X4
    PROTO_CX10_BLUE,    // Cheerson CX-10 blue board, newer red board, CX-10A, CX-10C, Floureon FX-10, CX-Stars (todo: add DM007 variant)
    PROTO_CX10_GREEN,   // Cheerson CX-10 green board
    PROTO_H7,           // EAchine H7, MoonTop M99xx
    PROTO_BAYANG,       // EAchine H8(C) mini, H10, BayangToys X6, X7, X9, JJRC JJ850, Floureon H101
    PROTO_SYMAX5C1,     // Syma X5C-1 (not older X5C), X11, X11C, X12
    PROTO_YD829,        // YD-829, YD-829C, YD-822 ...
    PROTO_H8_3D,        // EAchine H8 mini 3D, JJRC H20, H22
    PROTO_MJX,          // MJX X600 (can be changed to Weilihua WLH08, X800 or H26D)
    PROTO_SYMAXOLD,     // Syma X5C, X2
    PROTO_HISKY,        // HiSky RXs, HFP80, HCP80/100, FBL70/80/90/100, FF120, HMX120, WLToys v933/944/955 ...
    PROTO_KN,           // KN (WLToys variant) V930/931/939/966/977/988
    PROTO_YD717,        // Cheerson CX-10 red (older version)/CX11/CX205/CX30, JXD389/390/391/393, SH6057/6043/6044/6046/6047, FY326Q7, WLToys v252 Pro/v343, XinXun X28/X30/X33/X39/X40
    PROTO_FQ777124,     // FQ777-124 pocket drone
    PROTO_E010,         // EAchine E010, NiHui NH-010, JJRC H36 mini
    PROTO_BAYANG_SILVERWARE, // Bayang for Silverware with frsky telemetry
    PROTO_END
};

// EEPROM locationss
enum{
    ee_PROTOCOL_ID = 0,
    ee_TXID0,
    ee_TXID1,
    ee_TXID2,
    ee_TXID3
};

struct {
    uint16_t volt1;
    uint16_t rssi;
    uint8_t updated;
    uint32_t lastUpdate;
} telemetry_data;

float myProcessInput(int input, int inputmin, int inputmax, int expo)
{
  float inputexpo = map(input, inputmin, inputmax, -1000, 1000);
  inputexpo = inputexpo / 1000;
  //https://www.rcgroups.com/forums/showthread.php?375044-what-is-the-formula-for-the-expo-function/page2
  float outputexpo = -(((1.0 - ((100.0 - expo) / 100.0)) * pow(inputexpo, 3.0)) + (inputexpo * ((100.0 - expo) / 100.0)));
  outputexpo = outputexpo * 1000;
  int output = map(outputexpo, -1000, 1000, 1000, 2000);
  return output;
}

void setup()
{
    randomSeed((analogRead(A4) & 0x1F) | (analogRead(A5) << 5));
    pinMode(ledPin, OUTPUT);
    digitalWrite(ledPin, LOW); //start LED off
    pinMode(PPM_pin, INPUT);
    pinMode(MOSI_pin, OUTPUT);
    pinMode(SCK_pin, OUTPUT);
    pinMode(CS_pin, OUTPUT);
    pinMode(CE_pin, OUTPUT);
    pinMode(MISO_pin, INPUT);
    //pinMode(VRX2_IN_PIN, INPUT);
    //pinMode(VRY2_IN_PIN, INPUT);
    frskyInit();
    if (analogRead(VRX_IN_PIN) == 0 && analogRead(VRY_IN_PIN) == 0) {
    gGotStick = false;
  } else {
    gGotStick = true;
  }

    // Init PPM ISR setup
    attachInterrupt(digitalPinToInterrupt(PPM_pin), ISR_ppm, CHANGE);
    TCCR1A = 0;  //reset timer1
    TCCR1B = 0;
    TCCR1B |= (1 << CS11);  //set timer1 to increment every 1 us @ 8MHz, 0.5 us @16MHz

    set_txid(true); //Changed from false to true
}

void loop()
{
    static uint32_t current_millis;
    static uint32_t last_cppm_millis = 0;
    static uint32_t last_stick_millis = 0;
    //delay(20); //Less load on MCU better for ISR?
    uint32_t timeout=0;

    if(reset) {
        reset = false;
        current_protocol = PROTO_BAYANG;
        NRF24L01_Reset();
        NRF24L01_Initialize();
        init_protocol();
    }

    telemetry_data.updated = 0;

    switch(current_protocol) {
        case PROTO_CG023:
        case PROTO_YD829:
            timeout = process_CG023();
            break;
        case PROTO_V2X2:
            timeout = process_V2x2();
            break;
        case PROTO_CX10_GREEN:
        case PROTO_CX10_BLUE:
            timeout = process_CX10();
            break;
        case PROTO_H7:
            timeout = process_H7();
            break;
        case PROTO_BAYANG:
        case PROTO_BAYANG_SILVERWARE:
            timeout = process_Bayang();
            break;
        case PROTO_SYMAX5C1:
        case PROTO_SYMAXOLD:
            timeout = process_SymaX();
            break;
        case PROTO_H8_3D:
            timeout = process_H8_3D();
            break;
        case PROTO_MJX:
        case PROTO_E010:
            timeout = process_MJX();
            break;
        case PROTO_HISKY:
            timeout = process_HiSky();
            break;
        case PROTO_KN:
            timeout = process_KN();
            break;
        case PROTO_YD717:
            timeout = process_YD717();
            break;
        case PROTO_FQ777124:
            timeout = process_FQ777124();
            break;
    }

    current_millis = millis();
    if (gGotCppm) {
        gMode = MODE_CPPM;
        gGotCppm = false;
        last_cppm_millis = current_millis;
        ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
            if (gCppm[AILERON]) ppm[AILERON] = gCppm[AILERON];
            if (gCppm[ELEVATOR]) ppm[ELEVATOR] = gCppm[ELEVATOR];
            if (gCppm[THROTTLE]) ppm[THROTTLE] = gCppm[THROTTLE];
            if (gCppm[RUDDER]) ppm[RUDDER] = gCppm[RUDDER];
            if (gCppm[AUX1]) ppm[AUX1] = gCppm[AUX1];
            if (gCppm[AUX2]) ppm[AUX2] = gCppm[AUX2];
            if (gCppm[AUX3]) ppm[AUX3] = gCppm[AUX3];
            if (gCppm[AUX4]) ppm[AUX4] = gCppm[AUX4];
            if (gCppm[AUX5]) ppm[AUX5] = gCppm[AUX5];
            if (gCppm[AUX6]) ppm[AUX6] = gCppm[AUX6];
            if (gCppm[AUX7]) ppm[AUX7] = gCppm[AUX7];
            if (gCppm[AUX8]) ppm[AUX8] = gCppm[AUX8];
        }
        //Serial.print("MODE_CPPM"); Serial.print("  ");
        //Serial.print(gCppm[0]); Serial.print("  ");
        //Serial.print(gCppm[1]); Serial.print("  ");
        //Serial.print(gCppm[2]); Serial.print("  ");
        //Serial.print(gCppm[3]); Serial.println();
    } else if (current_millis >= last_cppm_millis + 200 && gGotStick == true) { //Switch back to STICK_MODE if GotCppm is false and GotStick is true
        gMode = MODE_STICK;
    } else if (current_millis >= last_cppm_millis + 200 && gGotStick == false) { //Switch back to FAILS_MODE if GotCppm is false and GotStick is false
        gMode = MODE_FAILS;
    }
  
    if (gMode == MODE_STICK && current_millis >= last_stick_millis + 20) {
        last_stick_millis = current_millis;
        gStick[AILERON] = myProcessInput(analogRead(VRX_IN_PIN), 0, 1023, 50);
        gStick[ELEVATOR] = myProcessInput(analogRead(VRY_IN_PIN), 0, 1023, 1);
        //gStick[AILERON] = map(analogRead(VRX_IN_PIN), 0, 1023, 2000, 1000);
        //gStick[ELEVATOR] = map(analogRead(VRY_IN_PIN), 0, 1023, 2000, 1000);
        if (gStick[AILERON]) ppm[AILERON] = gStick[AILERON];
        if (gStick[ELEVATOR]) ppm[ELEVATOR] = gStick[ELEVATOR];
        if (gStick[THROTTLE]) ppm[THROTTLE] = gStick[THROTTLE];
        if (gStick[RUDDER]) ppm[RUDDER] = gStick[RUDDER];
        if (gStick[AUX1]) ppm[AUX1] = gStick[AUX1];
        if (gStick[AUX2]) ppm[AUX2] = gStick[AUX2];
        if (gStick[AUX3]) ppm[AUX3] = gStick[AUX3];
        if (gStick[AUX4]) ppm[AUX4] = gStick[AUX4];
        if (gStick[AUX5]) ppm[AUX5] = gStick[AUX5];
        if (gStick[AUX6]) ppm[AUX6] = gStick[AUX6];
        if (gStick[AUX7]) ppm[AUX7] = gStick[AUX7];
        if (gStick[AUX8]) ppm[AUX8] = gStick[AUX8];
        //Serial.print("MODE_STICK"); Serial.print("  ");
        //Serial.print(analogRead(VRX_IN_PIN)); Serial.print("  ");
        //Serial.print(analogRead(VRY_IN_PIN)); Serial.print("  ");
        //Serial.print(gStick[AILERON]); Serial.print("  ");
        //Serial.print(gStick[ELEVATOR]); Serial.print("  ");
        //Serial.print(gStick[THROTTLE]); Serial.print("  ");
        //Serial.print(gStick[RUDDER]); Serial.println();
    }
    
    if (gMode == MODE_FAILS) {
        ppm[AILERON] = PPM_MID;
        ppm[ELEVATOR] = PPM_MID;
        ppm[THROTTLE] = PPM_MIN;
        ppm[RUDDER] = PPM_MID;
        ppm[AUX1] = PPM_MID;
        ppm[AUX2] = PPM_MID;
        ppm[AUX3] = PPM_MID;
        ppm[AUX4] = PPM_MID;
        ppm[AUX5] = PPM_MID;
        ppm[AUX6] = PPM_MID;
        ppm[AUX7] = PPM_MID;
        ppm[AUX8] = PPM_MID;
        Serial.print("MODE_FAILS"); Serial.print("  ");
        Serial.print(PPM_MID); Serial.print("  ");
        Serial.print(PPM_MID); Serial.print("  ");
        Serial.print(PPM_MIN); Serial.print("  ");
        Serial.print(PPM_MID); Serial.println();
    }
    
    while(micros() < timeout) {
        if(telemetry_data.updated) {
            frskyUpdate();
        }            
    }
    telemetry_data.updated = 0;
}

void set_txid(bool renew)
{
    uint8_t i;
    for(i=0; i<4; i++)
        transmitterID[i] = EEPROM.read(ee_TXID0+i);
    if(renew || (transmitterID[0]==0xFF && transmitterID[1]==0x0FF)) {
        for(i=0; i<4; i++) {
            transmitterID[i] = random() & 0xFF;
            EEPROM.update(ee_TXID0+i, transmitterID[i]); 
        }            
    }
}

void init_protocol()
{
    switch(current_protocol) {
        case PROTO_CG023:
        case PROTO_YD829:
            CG023_init();
            CG023_bind();
            break;
        case PROTO_V2X2:
            V2x2_init();
            V2x2_bind();
            break;
        case PROTO_CX10_GREEN:
        case PROTO_CX10_BLUE:
            CX10_init();
            CX10_bind();
            break;
        case PROTO_H7:
            H7_init();
            H7_bind();
            break;
        case PROTO_BAYANG:
        case PROTO_BAYANG_SILVERWARE:
            Serial.println("Init Bayang protocol");
            Bayang_init();
            Bayang_bind();
            break;
        case PROTO_SYMAX5C1:
        case PROTO_SYMAXOLD:
            Symax_init();
            break;
        case PROTO_H8_3D:
            H8_3D_init();
            H8_3D_bind();
            break;
        case PROTO_MJX:
        case PROTO_E010:
            MJX_init();
            MJX_bind();
            break;
        case PROTO_HISKY:
            HiSky_init();
            break;
        case PROTO_KN:
            kn_start_tx(true); // autobind
            break;
        case PROTO_YD717:
            YD717_init();
            break;
        case PROTO_FQ777124:
            FQ777124_init();
            FQ777124_bind();
            break;
    }
}

void ISR_ppm()
{
    #if F_CPU == 16000000
        #define PPM_SCALE 1L
    #elif F_CPU == 8000000
        #define PPM_SCALE 0L
    #else
        #error // 8 or 16MHz only !
    #endif
    static unsigned int pulse;
    static unsigned long counterPPM;
    static byte chan;
    counterPPM = TCNT1;
    TCNT1 = 0;
    gGotCppm=false;
    if(counterPPM < 510 << PPM_SCALE) {  //must be a pulse if less than 510us
        pulse = counterPPM;
    }
    else if(counterPPM > 1910 << PPM_SCALE) {  //sync pulses over 1910us
        chan = 0;
    }
    else{  //servo values between 510us and 2420us will end up here
        if(chan < CHANNELS) {
            gCppm[chan]= constrain((counterPPM + pulse) >> PPM_SCALE, PPM_MIN, PPM_MAX);
            if(chan==3)
                gGotCppm = true; // 4 first channels Ok
        }
        chan++;
    }
}