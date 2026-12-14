///---------------------------------------------------------------------------------------
//
// LCS - Block Track Manager
//
///---------------------------------------------------------------------------------------
// The block track object is one of the the key objects for the block track
// manager. 
//
//----------------------------------------------------------------------------------------
//
// LCS - Driver Library Code for Occupancy Detect extension boards
// Copyright (C) 2026 - 2027  Helmut Fieres
//
// This program is free software: you can redistribute it and/or modify it under 
// the terms of the GNU General Public License as published by the Free Software 
// Foundation, either version 3 of the License, or any later version.
//
// This program is distributed in the hope that it will be useful, but WITHOUT
// ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or FITNESS
// FOR A PARTICULAR PURPOSE.  See the GNU General Public License for more details.
// You should have received a copy of the GNU General Public License along with 
// this program. If not, see <http://www.gnu.org/licenses/>.
//
//  GNU General Public License:  http://opensource.org/licenses/GPL-3.0
//
//----------------------------------------------------------------------------------------
#include "LcsBlockTrackLib.h"
#include <math.h>

//----------------------------------------------------------------------------------------
// The BlockTrack Object local definitions. 
//
//----------------------------------------------------------------------------------------
namespace {

using namespace LCS;
using namespace CDC;

//----------------------------------------------------------------------------------------
// 
// 
//----------------------------------------------------------------------------------------
inline bool blockTrackDebugEnabled(  ) {

    return ( true ); // ??? for now ... 
}

inline bool blockTrackDebugRaiCom( ) {

    return(( blockTrackDebugEnabled ) &&  false ); // ???? for now ...
}

inline bool blockTrackDebugPowerMgt( ) {

    return(( blockTrackDebugEnabled ) &&  false ); // ???? for now ...
}


uint8_t rNumTimer = 0;
uint32_t timeToInterrupt = 2000; // ??? fix ...

//----------------------------------------------------------------------------------------
// Current measurement is done via measuring the voltage over a shunt resistor.
// Externally we think in milliAmps, internally we think in ADC digits. The 
// global variables contain the offset and conversion factor used when converting.
// Current measurement conversion
//
//----------------------------------------------------------------------------------------
uint32_t adcDigitsPerMilliAmpTimes1000;
uint16_t currentZeroOffset;

//----------------------------------------------------------------------------------------
// DCC track power management is responsible for detecting among other things
// short circuits. However, we do not want to shout down because of one single
// short circuit situation. Only when the situation occurs repeatedly we shut
// down.
//
//----------------------------------------------------------------------------------------
constexpr uint16_t MAX_OVERLOAD_EVENT_COUNT = 10;
constexpr uint16_t SAMPLE_SIZE              = 64;
constexpr uint16_t SAMPLE_INTERVAL_SIZE     = 16;

//----------------------------------------------------------------------------------------
// The DCC track object maintains an internal log facility for test and 
// debugging purposes. During operation a set of log entries can be recorded to
// a log buffer. A log entry consist of the header byte, which contains in the 
// first byte the 4-bit log id and the 4-bit length of the log data. A log entry
// can therefore record up to 16 bytes of payload. When writing to the log buffer,
// the index will always point to the next available position. Once the buffer
// is full, no further data can be added.
//
//----------------------------------------------------------------------------------------
enum LogId : uint8_t {

    LOG_NIL       = 0,
    LOG_BEGIN     = 1,
    LOG_END       = 2,
    LOG_TSTAMP    = 3,
    LOG_DCC_IDL   = 4,
    LOG_DCC_RST   = 5,
    LOG_DCC_PKT   = 6,
    LOG_DCC_RCM   = 7,
    LOG_VAL       = 8,
    LOG_INV       = 15
};

//----------------------------------------------------------------------------------------
// RailCom decoder table. The Railcom communication will send raw bytes where
// only four bits are "one" in a byte ( hamming weight 4 ). The first two bytes 
// are labelled "channel1" and the remaining six bytes are labelled "channel2". 
// The actual data is then encode using the table below. Each raw byte will be 
// translated to a 6 bits of data for the datagram to assemble. In total there 
// are therefore a maximum of 48bits that are transmitted in a railcom message.
//
//----------------------------------------------------------------------------------------
enum RailComDataBytes : uint8_t {

    INV   = 0xff,
    BUSY  = 0xfe,
    ACK   = 0xfd,
    NACK  = 0xfc,
    RSV1  = 0xfa,
    RSV2  = 0xf9,
    RSV3  = 0xf8
};

const uint8_t railComDecode[256] = {

    INV,    INV,    INV,    INV,    INV,    INV,    INV,    INV,    // 0
    INV,    INV,    INV,    INV,    INV,    INV,    INV,    ACK,

    INV,    INV,    INV,    INV,    INV,    INV,    INV,    0x33,   // 1
    INV,    INV,    INV,    0x34,   INV,    0x35,   0x36,   INV,

    INV,    INV,    INV,    INV,    INV,    INV,    INV,    0x3A,   // 2
    INV,    INV,    INV,    0x3B,   INV,    0x3C,   0x37,   INV,

    INV,    INV,    INV,    0x3F,   INV,    0x3D,   0x38,   INV,    // 3
    INV,    0x3E,   0x39,   INV,    NACK,   INV,    INV,    INV,

    INV,    INV,    INV,    INV,    INV,    INV,    INV,    0x24,   // 4
    INV,    INV,    INV,    0x23,   INV,    0x22,   0x21,   INV,

    INV,    INV,    INV,    0x1F,   INV,    0x1E,   0x20,   INV,    // 5
    INV,    0x1D,   0x1C,   INV,    0x1B,   INV,    INV,    INV,

    INV,    INV,    INV,    0x19,   INV,    0x18,   0x1A,   INV,    // 6
    INV,    0x17,   0x16,   INV,    0x15,   INV,    INV,    INV,

    INV,    0x25,   0x14,   INV,    0x13,   INV,    INV,    INV,    // 7
    0x32,   INV,    INV,    INV,    INV,    INV,    INV,    INV,

    INV,    INV,    INV,    INV,    INV,    INV,    INV,    RSV2,   // 8
    INV,    INV,    INV,    0x0E,   INV,    0x0D,   0x0C,   INV,

    INV,    INV,    INV,    0x0A,   INV,    0x09,   0x0B,   INV,    // 9
    INV,    0x08,   0x07,   INV,    0x06,   INV,    INV,    INV,

    INV,    INV,    INV,    0x04,   INV,    0x03,   0x05,   INV,    // a
    INV,    0x02,   0x01,   INV,    0x00,   INV,    INV,    INV,

    INV,    0x0F,   0x10,   INV,    0x11,   INV,    INV,    INV,    // b
    0x12,   INV,    INV,    INV,    INV,    INV,    INV,    INV,

    INV,    INV,    INV,    RSV1,   INV,    0x2B,   0x30,   INV,    // c
    INV,    0x2A,   0x2F,   INV,    0x31,   INV,    INV,    INV,

    INV,    0x29,   0x2E,   INV,    0x2D,   INV,    INV,    INV,    // d
    0x2C,   INV,    INV,    INV,    INV,    INV,    INV,    INV,

    INV,    RSV3,   0x28,   INV,    0x27,   INV,    INV,    INV,    // e
    0x26,   INV,    INV,    INV,    INV,    INV,    INV,    INV,

    ACK,    INV,    INV,    INV,    INV,    INV,    INV,    INV,    // f
    INV,    INV,    INV,    INV,    INV,    INV,    INV,    INV,
};

//----------------------------------------------------------------------------------------
// Railcom datagrams are sent from a mobile or a stationary decoder.
//
//----------------------------------------------------------------------------------------
enum railComDatagramType : uint8_t {

    RX_DG_TYPE_UNDEFINED  = 0,
    RC_DG_TYPE_MOB        = 1,
    RC_DG_TYPE_STAT       = 2
};

//----------------------------------------------------------------------------------------
// Each mobile decoder railcom datagram will start with an ID field of four 
// bits. Channel one will use only the ADR_HIG and ADR_LOW Ids. All IDs can be
// used for channel 2. Since decoders answer on channel one for each DCC packet 
// they receive, here is a good chance that channel 1 will contains nonsense 
// data. This is different for channel two, where only the addressed decoder 
// explicitly answers. To decide whether a railcom message is valid, you should
// perhaps ignore channel 1 data and just check channel 2 for this purpose. A 
// RailCom datagram starts with the 4-bit ID and an 8 to 32bit payload.     
//
//      RC_DG_MOB_ID_POM       ( 0  )  - 12bit
//      RC_DG_MOB_ID_ADR_HIGH  ( 1  )  - 12bit
//      RC_DG_MOB_ID_ADR_LOW   ( 2  )  - 12bit
//      RC_DG_MOB_ID_APP_EXT   ( 3  )  - 18bit
//      RC_DG_MOB_ID_APP_DYN   ( 7  )  - 18bit
//      RC_DG_MOB_ID_XPOM_1    ( 8  )  - 36bit
//      RC_DG_MOB_ID_XPOM_2    ( 9  )  - 36bit
//      RC_DG_MOB_ID_XPOM_3    ( 10 )  - 36bit
//      RC_DG_MOB_ID_XPOM_4    ( 11 )  - 36bit
//      RC_DG_MOB_ID_TEST      ( 12 )  - ignore
//      RC_DG_MOB_ID_SEARCH    ( 14 )  - 48bit
//
// A datagram with the ID 14 is a DDC-A datagram and all 8 datagram bytes are 
// combined to an 48bit datagram. A datagram packet can also contain more than 
// one datagram. For example there could be two 18-bit length datagram in one 
// packet or 3 12-bit packets and so on. Finally, unused bytes in channel two 
// could contain an ACK to fill them up.
//
//----------------------------------------------------------------------------------------
enum railComDatagramMobId : uint8_t {

    RC_DG_MOB_ID_POM        = 0,
    RC_DG_MOB_ID_ADR_HIGH   = 1,
    RC_DG_MOB_ID_ADR_LOW    = 2,
    RC_DG_MOB_ID_APP_EXT    = 3,
    RC_DG_MOB__IDAPP_DYN    = 7,
    RC_DG_MOB_ID_XPOM_1     = 8,
    RC_DG_MOB_ID_XPOM_2     = 9,
    RC_DG_MOB_ID_XPOM_3     = 10,
    RC_DG_MOB_ID_XPOM_4     = 11,
    RC_DG_MOB_ID_TEST       = 12,
    RC_DG_MOB_ID_SEARCH     = 14
};

//----------------------------------------------------------------------------------------
// Similar to the mobile decode, a stationary decoder datagram will start an ID 
// field of four bits. Stationary decoders also define a datagram with "SRQ" and 
// no ID field to request service from the base station.
//
// ??? to fill in ...
//
//      RC_DG_STAT_ID_SRQ       ( 0  )  - 12bit
//      RC_DG_STAT_ID_POM       ( 1  )  - 12bit
//      RC_DG_STAT_ID_STAT1     ( 4  )  - 12bit
//      RC_DG_STAT_ID_TIME      ( 5  )  - xxbit
//      RC_DG_STAT_ID_ERR       ( 6  )  - xxbit
//      RC_DG_STAT_ID_XPOM_1    ( 8  )  - 36bit
//      RC_DG_STAT_ID_XPOM_2    ( 9  )  - 36bit
//      RC_DG_STAT_ID_XPOM_3    ( 10 )  - 36bit
//      RC_DG_STAT_ID_XPOM_4    ( 11 )  - 36bit
//      RC_DG_STAT_ID_TEST      ( 12 )  - ignore
//
//----------------------------------------------------------------------------------------
enum railComDatagramStatId : uint8_t {

    RC_DG_STAT_ID_SRQ       = 0,
    RC_DG_STAT_ID_POM       = 1,
    RC_DG_STAT_ID_STAT1     = 4,
    RC_DG_STAT_ID_TIME      = 5,
    RC_DG_STAT_ID_ERR       = 6,
    RC_DG_STAT_ID_DYN       = 7,
    RC_DG_STAT_ID_XPOM_1    = 8,
    RC_DG_STAT_ID_XPOM_2    = 9,
    RC_DG_STAT_ID_XPOM_3    = 10,
    RC_DG_STAT_ID_XPOM_4    = 11,
    RC_DG_STAT_ID_TEST      = 12
};

//----------------------------------------------------------------------------------------
// Utility function to map a DCC address to a railcom decoder type.
//
//----------------------------------------------------------------------------------------
inline uint8_t mapDccAdrToRailComDatagramType( uint16_t adr ) {

    if      (( adr >= 1 )   && ( adr <= 127 ))  return ( RC_DG_TYPE_MOB );
    else if (( adr >= 128 ) && ( adr <= 191 ))  return ( RC_DG_TYPE_STAT );
    else if (( adr >= 192 ) && ( adr <= 231 ))  return ( RC_DG_TYPE_MOB );
    else                                        return ( RX_DG_TYPE_UNDEFINED );
}

//----------------------------------------------------------------------------------------
// Setup the current measurement conversion. While externally we think in 
// milliAmps, internally we just thing in digit values. For convenience, the
// setup tales as input all the relevant hardware data and computes the 
// conversion factors. Our model is a ADC pin at the controller, an opAmp for
// amplification and a shunt resistor where the voltage is measured.
//
//  referenceMilliVolt      - ADC reference voltage in mV
//  shuntMilliOhm           - Shunt resistance in milliOhms
//  amplifierGain           - Amplifier gain
//  adcBits                 - ADC resolution
//  zeroOffset              - ADC value at zero current
//
// We keep for our conversion routines "currentCountsPerMilliAmpTimes1000", 
// which contains ADC counts per mA, multiplied by 1000 for fixed-point 
// precision.
//
// Formulas:
//
//  ADC counts per mA:
//
//     Vshunt = I[mA] * R[mOhm] / 1000
//     Vadc   = Vshunt * gain
//
//     ADC = Vadc * adcMax / Vref
//
//  Therefore:
//    
//               R[mOhm] * gain * adcMax
//      ADC/mA = -------------------------
//               1000 * Vref[mV]
//
//  Store ADC/mA multiplied by 1000 in "currentCountsPerMilliAmpTimes1000".
//
//----------------------------------------------------------------------------------------
void currentSenseSetup( uint16_t referenceMilliVolt,
                        uint16_t shuntMilliOhm,
                        uint16_t amplifierGain,
                        uint16_t adcBits,
                        uint16_t zeroOffset ) {

    uint32_t adcMax     = (1UL << adcBits) - 1;
    uint64_t numerator  = (uint64_t)shuntMilliOhm *
                          (uint64_t)amplifierGain *
                          (uint64_t)adcMax *
                          1000ULL;

    adcDigitsPerMilliAmpTimes1000 =
        (uint32_t) ((numerator + ((uint64_t)referenceMilliVolt * 500ULL )) /
                    ((uint64_t) referenceMilliVolt * 1000ULL ));

    currentZeroOffset = zeroOffset;
}

//----------------------------------------------------------------------------------------
// Current conversion routines.
//
//----------------------------------------------------------------------------------------
uint16_t milliAmpToAdcDigits( uint16_t milliAmp ) {
    
    uint64_t value = ((uint64_t) milliAmp *
                      (uint64_t) adcDigitsPerMilliAmpTimes1000 +
                      500ULL ) / 1000ULL;

    return ((uint16_t) value + currentZeroOffset );
}

uint16_t adcDigitsToMilliAmp( uint16_t adcValue ) {

    if ( adcValue <= currentZeroOffset ) return ( 0 );

    uint32_t value = adcValue - currentZeroOffset;

    uint64_t result = ((uint64_t) value * 1000ULL +
                       ((uint64_t) adcDigitsPerMilliAmpTimes1000 / 2ULL )) /
                       (uint64_t) adcDigitsPerMilliAmpTimes1000;

    return (uint16_t)result;
}

// ??? we need a timer for power management....

//----------------------------------------------------------------------------------------
// The DccTrack timer interrupt handler routine implements the heartbeat of the 
// DCC system. The two DCC track signal generators state machines MAIN and PROG 
// use the same timer interrupt handler. Upon the timer interrupt, we first  
// update the time left counters. If a counter falls to zero, the signal state 
// machine for that track will run and set the DCC signal levels. The state 
// machine returns the time interval it expects to be called again and a 
// possible follow up action code. 
//
// After handling both state machines, the timer is set to the smaller new 
// remaining minimum time interval of both state machines. This is the time when 
// the next state machine in one of the signal generators needs to run. It is 
// important to always have the timer running, so we keep decrementing the ticks
// to interrupt values.
//
// If a state machine determined that it needs to do some more elaborate action, 
// the interrupt handler runs part two of its work. See "followUpDccTrackWork"
// what needs to be done.
//
//----------------------------------------------------------------------------------------
void timerCallback( uint32_t timerVal ) {

    // ??? do whatever work ...

    setRepeatingTimerLimit( rNumTimer, timeToInterrupt );
} 

//----------------------------------------------------------------------------------------
// When all block track objects are initialized, the last thing to do before 
// operation is to  start the timer heartbeat. We start by firing up the timer 
// with a first short delay, so when it expires the timer interrupt routine 
// runs the state machines.
//
//----------------------------------------------------------------------------------------
uint8_t initBlockTrackProcessing( ) {

    rNumTimer           = 0;
    timeToInterrupt     = 0;
    
    uint8_t rStat = configureTimer( rNumTimer, timerCallback );
    if ( rStat != LCS_OK ) return( rStat );
        
    return( startRepeatingTimer( rNumTimer, 2000 )); // ??? fix ...
}   

}; // namespace

//========================================================================================
//========================================================================================
//
// Class part.
//
//========================================================================================
//========================================================================================
using namespace CDC;
using namespace LCS;

//----------------------------------------------------------------------------------------
// The DCC tracks are initialized with a set of class routines. The create track
// class routines create the track object and perform the setup. The creation 
// status is recorded in the error field of the the track object.
//
//----------------------------------------------------------------------------------------
LcsBlockTrack *LcsBlockTrack::createBlockTrack( LcsBlockTrackDesc *desc ) {

    LcsBlockTrack *tmp = new LcsBlockTrack( );
    tmp -> setupBlockTrack( desc );
    return( tmp );
}

//----------------------------------------------------------------------------------------
// Start the DCC processing. The DCC signal generation is done through a state
// machine that is invoked when the DCC timer interrupts. The idea is that the 
// program first creates all the DCC track objects, does whatever else needs to 
// be initialized and then starts the signal generation with this routine.
//
// We make sure that both objects have been created before starting the timer.
//
//----------------------------------------------------------------------------------------
uint8_t LcsBlockTrack::startBlockProcessing( uint8_t rNumTimerIn ) {

    // ??? what to check ?

    return (  initBlockTrackProcessing( ));
}

//========================================================================================
//========================================================================================
//
// Object part.
//
//========================================================================================
//========================================================================================

//----------------------------------------------------------------------------------------
// Object instance section. The DccTrack constructor. Nothing to do so far.
//
//----------------------------------------------------------------------------------------
LcsBlockTrack::LcsBlockTrack( ) { }

//----------------------------------------------------------------------------------------
// "setupBlockTrack" performs the setup tasks for the block track. 

// We configure 
// hardware, DCC packet options such as preamble and postamble length, initial
// state machine state current consumption limit and load the initial packet 
// into the active buffer. There is quite a list of parameters and options 
// that can be set. 
//
// This routine does the parameter checking, and ensures consistency, except
// when critical parameters are wrong. The error is returned via a flag in the
// flag variable and the error code field.
//
//
//----------------------------------------------------------------------------------------
bool LcsBlockTrack::setupBlockTrack( LcsBlockTrackDesc* tDesc ) {

    flags                       = DT_F_NIL;
    errCode                     = LCS_OK;
    options                     = tDesc -> options;
    
    rNumEnable                  = tDesc -> rNumEnable;
    rNumControl                 = tDesc -> rNumControl;
    rNumSense                   = tDesc -> rNumSense;
    rNumUartRx                  = tDesc -> rNumUartRx;

    limitCurrentMilliAmp        = tDesc -> limitCurrentMilliAmp;
    maxCurrentMilliAmp          = tDesc -> maxCurrentMilliAmp;
    overloadEventThreshold      = tDesc -> overloadEventThreshold;

    sampleCount                 = 0;
    sampleSize                  = SAMPLE_SIZE;
    sampleSum                   = 0;

    sampleIntervalCount         = 0;
    sampleIntervalSize          = SAMPLE_INTERVAL_SIZE;

    referenceMilliVolt          = tDesc -> referenceMilliVolt;
    shuntMilliOhm               = tDesc -> shuntMilliOhm;
    amplifierGain               = tDesc -> amplifierGain;
    adcBitResolution            = tDesc -> adcBitResolution; 
    adcZeroOffset               = tDesc -> adcZeroOffset;
    trackMode                   = tDesc -> initTrackMode;

    if ((  rNumEnable   == CDC_RN_UNDEFINED )   ||
        (  rNumControl  == CDC_RN_UNDEFINED )   ||
        (  rNumSense    == CDC_RN_UNDEFINED )) {

        flags   = DT_F_SETUP_ERROR;
        errCode = ERR_BLK_RNUM_CONFIG_ERR;
        return( false );
    }

    if (( trackMode == DT_M_RAILCOM ) && ( rNumUartRx == CDC_RN_UNDEFINED )) {

        flags   = DT_F_SETUP_ERROR;
        errCode = ERR_BLK_RNUM_CONFIG_ERR;
        return( false );
    }

    if ( configureDio( rNumEnable ) != LCS_OK ) {

        flags   = DT_F_SETUP_ERROR;
        errCode = ERR_BLK_ENABLE_RNUM_ERR;
        return( false );
    }
    
    if ( configureDio( rNumControl ) != LCS_OK ) {

        flags   = DT_F_SETUP_ERROR;
        errCode = ERR_BLK_CONTROL_RNUM_ERR;
        return( false );
    }

    if ( configureAdc( rNumSense ) != LCS_OK ) {

        flags   = DT_F_SETUP_ERROR;
        errCode = ERR_BLK_SENSE_RNUM_ERR;
        return( false );
    }

    writeDio( rNumEnable, false );
    writeDio( rNumControl, false, false );

    if ( trackMode == DT_M_RAILCOM ) {

        if ( configureUart( rNumUartRx ) != LCS_OK ) { 
       
            flags   = DT_F_SETUP_ERROR;
            errCode = ERR_BLK_UART_RNUM_ERR;
            return ( false );
        }
    }

    limitCurrentMilliAmp    = clampU16( limitCurrentMilliAmp, 
                                        0, 
                                        maxCurrentMilliAmp );

    overloadEventThreshold  = clampU16( overloadEventThreshold, 
                                        0, 
                                        MAX_OVERLOAD_EVENT_COUNT );

    limitCurrentDigitValue  = milliAmpToAdcDigits( limitCurrentMilliAmp );
    actualCurrentDigitValue = 0;
   
    setTrackMode( trackMode );
    return ( true );
}

// ??? how would we actually do that ?
//----------------------------------------------------------------------------------------
// Railcom. If the cutout period and the RailCom feature is enabled, the signal 
// state machine will also start and stop the UART reader for RailCom data. The 
// final message is then to handle that message. In the cutout period, a decoder 
// sends 8 data bytes. They are divided into two channels, 2 bytes and another 6 
// bytes. The bytes themselves are encoded such that each byte has four bits set, 
// i.e. a hamming weight of 4. The first channel is used to just send the engine
// address when the decoder is addressed. The second channel is used only when 
// the decoder is explicitly addressed via a CV operation command to provide the
// answer to the request.
//
// The received datagrams are also recorded in the DCC_LOG, if enabled.
//
// ??? under construction.... we could store the last loco address in some 
// global variable. We could store the channel 2 datagram in the corresponding
// session. Still, both pieces of data needs to go somewhere before the next 
// message is received...
//
// This routine is part of the interrupt code path. 
//----------------------------------------------------------------------------------------
void LcsBlockTrack::startRailComIO( ) {

    startUartRead( rNumUartRx );
}

void LcsBlockTrack::stopRailComIO( ) {

    stopUartRead( rNumUartRx );
}

uint8_t LcsBlockTrack::handleRailComMsg( ) {

    railComBufIndex = getUartBuffer( rNumUartRx, 
                                     railComMsgBuf, 
                                     sizeof( railComMsgBuf ));

    writeLogData( LOG_DCC_RCM, railComMsgBuf, railComBufIndex );

    for ( uint8_t i = 0; i < railComBufIndex; i++ ) {

        uint8_t dataByte = railComDecode[ railComMsgBuf[ i ]];

        if ( dataByte == ACK ) {

        }
        else if ( dataByte == NACK ) {

        }
        else if ( dataByte == BUSY ) {

        }
        else if ( dataByte < 64 ) {

            // ??? valid packet. A railCom message can have multiple datagrams
            // we would need to handle each datagram, one at a time or fill them 
            // into a kind of structure
            // that has a slot for the up to maximum 4 datagrams per railCom
            // cutout period.
        }
        else {

            // ??? invalid packet ... 
            // if this is channel2, discard the entire message.
        }

        railComMsgBuf[ i ] = dataByte;
    }

    flags &= ~ DT_F_RAILCOM_MSG_PENDING;
    return ( LCS_OK );
}

// ??? not very useful, but good for debugging and initial testing .... 
// and railcom works like a champ :-)

uint8_t LcsBlockTrack::getRailComMsg( uint8_t *buf, uint8_t bufLen ) {

    if (( railComBufIndex > 0 ) && ( bufLen > 0 )) {

        uint8_t i = 0;

        do {

            buf[ i ] = railComMsgBuf[ i ];
            i++;

        } while (( i < railComBufIndex ) && ( i < bufLen ));

        return ( i );

    } else return ( 0 );
}

//----------------------------------------------------------------------------------------
// DCC track power management functions. 
//
// ??? combine with set track mode ? 
//----------------------------------------------------------------------------------------
void LcsBlockTrack::powerEnable( bool enable ) {

    if ( enable ) {

        actualCurrentDigitValue             = 0;
        highWaterMarkDigitValue             = 0;
        overloadEventCount                  = 0;
        sampleIntervalCount                 = 0;
        sampleSum                           = 0; 
        sampleCount                         = 0;

        flags &= ~ DT_F_POWER_OVERLOAD;
        flags |= DT_F_POWER_ON;
    }
    else {

        flags &= ~ DT_F_POWER_ON;
    }

   writeDio( rNumEnable, enable );
}

//----------------------------------------------------------------------------------------
// "setTrackMode" is the entry point to set the track type. For the different 
// modes, we set the packet characteristics and point the track state machine
// at the respective start. 
//
// ??? do we need to stop the state machine first ?
// ??? do we need to clear any pending packet ?
//----------------------------------------------------------------------------------------
void  LcsBlockTrack::setTrackMode( BlockTrackMode mode ) {

    trackMode  = mode;

    switch ( trackMode ) {

        case DT_M_PLAIN: {

        } break;

        case DT_M_CUTOUT: {

            flags   |=  DT_F_CUTOUT_ON;
           
        } break;

        case DT_M_RAILCOM: {

            flags   |=  DT_F_CUTOUT_ON | DT_F_RAILCOM_ON;

        } break;

        case DT_M_ACC_DETECT: {

        } break;

        default: {

        }
    }
}

// ??? adapt ...
//----------------------------------------------------------------------------------------
// This function is called by the DCC signal state machine to analyze the 
// H-Bridge power consumption. It is invoked on the second half of a ZERO bit.
// The sample is taken at the middle of this part of the 
// signal, to have a stable measurement.
// 
// If the sample is higher than the current limit, we count N of such samples
// in a row, and if so, stop the bridge.
//
// For supporting ACC detect, we keep a high water value mark, which is updated
// if the current sample is higher than the high water mark.
//
// Finally, we add the square of every Nth sample ( sampleIntervalCount) to a 
// sum. When we have "sampleCount" samples, we set the power sample pending flag
// to indicate that we have a representative sample. When the caller wants to 
// know the current consumption it is a matter of dividing the sum by the number
// of samples and taking the square root.
//
// This routine runs as part of the interrupt request handler!
//----------------------------------------------------------------------------------------
void LcsBlockTrack::powerManagement( ) {

    uint16_t adcVal;
    uint8_t  rStat = readAdc( rNumSense, &adcVal );

    actualCurrentDigitValue = adcVal;

    if ( actualCurrentDigitValue > highWaterMarkDigitValue ) 
            highWaterMarkDigitValue = actualCurrentDigitValue;

    if ( actualCurrentDigitValue > limitCurrentDigitValue ) {

        overloadEventCount ++;

        if ( overloadEventCount > overloadEventThreshold ) {

            flags |= DT_F_POWER_OVERLOAD;
            flags &= ~DT_F_POWER_ON;

            writeDio( rNumEnable, false );
        }
    }
    else overloadEventCount = 0;

    if ( sampleCount < sampleSize ) {

        sampleIntervalCount ++;
        if ( sampleIntervalCount >= sampleIntervalSize ) {

            sampleIntervalCount = 0;
            sampleSum += ( uint32_t) actualCurrentDigitValue * 
                                ( uint32_t) actualCurrentDigitValue;

            sampleCount ++;
        }    
    }
    else flags |= DT_F_POWER_SAMPLE_PENDING;
}

//----------------------------------------------------------------------------------------
// Some getter / setter functions. Straightforward.
//
//----------------------------------------------------------------------------------------
uint16_t LcsBlockTrack::getFlags( ) {

    return ( flags );
}

uint16_t LcsBlockTrack::getOptions( ) {

    return ( options );
}

bool LcsBlockTrack::isPowerOn( ) {

    return ( flags & DT_F_POWER_ON );
}

bool LcsBlockTrack::isPowerOverload( ) {

    return ( flags & DT_F_POWER_OVERLOAD );
}

uint8_t LcsBlockTrack::getErrCode( ) {

    return ( errCode );
}

BlockTrackMode LcsBlockTrack::getTrackMode( ) {

    return( trackMode );
}

uint16_t LcsBlockTrack::getActualCurrent( ) {

    return ( adcDigitsToMilliAmp( actualCurrentDigitValue ));
}

uint16_t LcsBlockTrack::getLimitCurrent( ) {

    return ( limitCurrentMilliAmp );
}

uint16_t LcsBlockTrack::getMaxCurrent( ) {

    return ( maxCurrentMilliAmp );
}

void LcsBlockTrack::setLimitCurrent( uint16_t val ) {

    if ( val > maxCurrentMilliAmp  ) val = maxCurrentMilliAmp;

    limitCurrentMilliAmp    = val;
    limitCurrentDigitValue  = milliAmpToAdcDigits( val );
}

//----------------------------------------------------------------------------------------
// The "getRMSCurrent" function returns the power consumption based on the 
// samples taken. 
//
//----------------------------------------------------------------------------------------
uint16_t LcsBlockTrack::getRMSCurrent( ) {

    uint16_t res = adcDigitsToMilliAmp( sqrt( res / sampleSize ));

    sampleSum           = 0;
    sampleCount         = 0;
    sampleIntervalCount = 0;

    flags &= ~DT_F_POWER_SAMPLE_PENDING;

    return ( res );
}

//----------------------------------------------------------------------------------------
// The log management routines. A typical transaction to log would start the 
// logging process and then end it after the operation to analyze/debug. The 
// "enableLog" call should be used to enable the logging process all together, 
// the other calls will only do work when the log is enabled. With this call 
// the recording process could be controlled from a command line setting or so.
// "beginLog" and "endLog" start and end a recording sequence.
//
// This routine is part of the interrupt code path. 
//----------------------------------------------------------------------------------------
void LcsBlockTrack::enableLog( bool enable ) {

    if ( enable ) {

        flags |= DT_F_LOG_ENABLED;
        flags &= ~ DT_F_LOG_ACTIVE;
    }
    else {

        flags &= ~ DT_F_LOG_ENABLED;
        flags &= ~ DT_F_LOG_ACTIVE;
    } 
}

void LcsBlockTrack::beginLog( ) {

    if ( flags & DT_F_LOG_ENABLED ) {

        flags |= DT_F_LOG_ACTIVE;
        logBufOfs = 0;
        writeLogId( LOG_BEGIN );
        writeLogTs( );
    }
}

void LcsBlockTrack::endLog( ) {

    if ( flags & DT_F_LOG_ACTIVE ) {

        writeLogTs( );
        writeLogId( LOG_END );
        flags &= ~ DT_F_LOG_ACTIVE;
    }
}

//----------------------------------------------------------------------------------------
// There are a couple of routines to write the log data when logging is active. 
// The order of data entry for numeric types is big endian, i.e. most significant
// byte first. The maximum buffer size is 16 bytes.
//
//----------------------------------------------------------------------------------------
void LcsBlockTrack::writeLogData( uint8_t id, uint8_t *buf, uint8_t len ) {

    if ( flags & DT_F_LOG_ACTIVE ) {

        len = len % 16;
        if ( logBufOfs + len + 1 < LOG_BUF_SIZE ) {

            logBuf[ logBufOfs ++ ] = ( id << 4 ) | len;
            for ( uint8_t i = 0; i < len; i++ ) logBuf[ logBufOfs ++ ] = buf[ i ];
        }
    }
}

void LcsBlockTrack::writeLogId( uint8_t id ) {

    if ( flags & DT_F_LOG_ACTIVE ) logBuf[ logBufOfs ++ ] = ( id << 4 );
}

void LcsBlockTrack::writeLogTs( ) {

    if ( flags & DT_F_LOG_ACTIVE ) {

        uint32_t ts = getMicros( );
        logBuf[ logBufOfs ++ ] = ( LOG_TSTAMP << 4 ) | 4;
        logBuf[ logBufOfs ++ ] = ( ts >> 24 ) & 0xFF;
        logBuf[ logBufOfs ++ ] = ( ts >> 16 ) & 0xFF;
        logBuf[ logBufOfs ++ ] = ( ts >> 8  ) & 0xFF;
        logBuf[ logBufOfs ++ ] = ( ts >> 0  ) & 0xFF;
    }
}

void LcsBlockTrack::writeLogVal( uint8_t valId, uint16_t val ) {

    if ( flags & DT_F_LOG_ACTIVE ) {

        logBuf[ logBufOfs ++ ] = ( LOG_VAL << 4 ) | 3;
        logBuf[ logBufOfs ++ ] = valId;
        logBuf[ logBufOfs ++ ] = val >> 8;
        logBuf[ logBufOfs ++ ] = val & 0xFF;
    }
}

//----------------------------------------------------------------------------------------
// There are a couple of routines to print out the log data.
//
//----------------------------------------------------------------------------------------
void LcsBlockTrack::printLogTimeStamp( uint16_t ofs ) {

    uint32_t ts = logBuf[ ofs ];
    ts = ( ts << 8 ) | logBuf[ ofs + 1 ];
    ts = ( ts << 8 ) | logBuf[ ofs + 2 ];
    ts = ( ts << 8 ) | logBuf[ ofs + 3 ];
    usbIoPrintf( CDC_USB_CONSOLE, "0x%x", ts );
}

void LcsBlockTrack::printLogVal( uint16_t ofs ) {

    uint16_t val = logBuf[ ofs ] << 8 | logBuf[ ofs + 1 ];
    usbIoPrintf( CDC_USB_CONSOLE, "0x%04x", val );
}

void LcsBlockTrack::printLogData( uint16_t ofs, uint8_t len ) {

    for ( int i = 0; i < len; i++ ) {
        
        usbIoPrintf( CDC_USB_CONSOLE, "0x%02x ", logBuf[ ofs + i ] );
    }
}

uint8_t LcsBlockTrack::printLogEntry( uint16_t ofs ) {

    if ( ofs >= LOG_BUF_SIZE ) return( 0 );

    uint8_t logEntryId  = logBuf[ ofs ] >> 4;
    uint8_t logEntryLen = logBuf[ ofs ] & 0x0F;

    switch ( logEntryId ) {

        case LOG_NIL:      usbIoPrintf( CDC_USB_CONSOLE, "NIL        " ); break;
        case LOG_BEGIN:    usbIoPrintf( CDC_USB_CONSOLE, "BEGIN      " ); break;
        case LOG_END:      usbIoPrintf( CDC_USB_CONSOLE, "END        " ); break;
        case LOG_TSTAMP:   usbIoPrintf( CDC_USB_CONSOLE, "TSTAMP     " ); break;
        case LOG_DCC_IDL:  usbIoPrintf( CDC_USB_CONSOLE, "DCC_IDLE   " ); break;
        case LOG_DCC_RST:  usbIoPrintf( CDC_USB_CONSOLE, "DCC_RESET  " ); break;
        case LOG_DCC_PKT:  usbIoPrintf( CDC_USB_CONSOLE, "DCC_PKT    " ); break;
        case LOG_DCC_RCM:  usbIoPrintf( CDC_USB_CONSOLE, "DCC_RCOM   " ); break;
        case LOG_VAL:      usbIoPrintf( CDC_USB_CONSOLE, "VAL        " ); break;
        default: {
            
            usbIoPrintf( CDC_USB_CONSOLE, "INVALID ( 0x%02 )", logBuf[ ofs ] >> 4 );
        }
    }

    if      ( logEntryId == LOG_TSTAMP  )  printLogTimeStamp( ofs + 1 );
    else if ( logEntryId == LOG_VAL     )  printLogVal( ofs + 1 );
    else                                   printLogData( ofs + 1, logEntryLen );

    return ( logEntryLen + 1 );
}

void LcsBlockTrack::printLog( ) {

    if ( flags & ( ~ DT_F_LOG_ENABLED )) {

        usbIoPrintf( CDC_USB_CONSOLE, "DCC Log disabled\n" );
    }

    if ( flags & ( ~ DT_F_LOG_ACTIVE )) {

        usbIoPrintf( CDC_USB_CONSOLE, "DCC not active\n" );
    }

    if ( logBufOfs == 0 ) {

        usbIoPrintf( CDC_USB_CONSOLE, "DCC Log Buf: Nothing recorded\n" );
    }

    usbIoPrintf( CDC_USB_CONSOLE, "\n" );

    uint16_t entryIndex  = 0;
    uint8_t  entryLen    = 0;

    while ( entryIndex < logBufOfs ) {

        entryLen = printLogEntry( entryIndex );
        usbIoPrintf( CDC_USB_CONSOLE, "\n" );

        if ( entryLen > 0 ) entryIndex += entryLen;
        else                break;
    }
}

//----------------------------------------------------------------------------------------
// Print out the DCC Track configuration data.
//
//----------------------------------------------------------------------------------------
void LcsBlockTrack::printBlockTrackConfig( ) {

    usbIoPrintf( CDC_USB_CONSOLE, "DccTrack Config: " );

    if ( options & DT_OPT_SERVICE_MODE ) 
        usbIoPrintf( CDC_USB_CONSOLE, "PROG\n" );
    else                                       
        usbIoPrintf( CDC_USB_CONSOLE, "MAIN\n" );

    usbIoPrintf( CDC_USB_CONSOLE, "  Config options: 0x%x\n", options );
    usbIoPrintf( CDC_USB_CONSOLE, "  Config flags: 0x%x\n", flags );
    usbIoPrintf( CDC_USB_CONSOLE, "  Track mode: 0x%x\n", trackMode );
   
    usbIoPrintf( CDC_USB_CONSOLE, 
                 "  Current Limit(mA): %d Current Max(mA): %d\n",
                 getLimitCurrent( ), getMaxCurrent( ));
    
    usbIoPrintf( CDC_USB_CONSOLE, 
                 "  Limit Digit Value: %d\n", 
                 limitCurrentDigitValue );

    usbIoPrintf( CDC_USB_CONSOLE, 
                 "  Ack Threshold Digit Value:%d\n", 
                 ackThresholdDigitValue );

    usbIoPrintf( CDC_USB_CONSOLE, 
                 "  Sample Size: %d, Sample Interval: %d\n",
                 sampleCount, sampleIntervalCount );             

    usbIoPrintf( CDC_USB_CONSOLE, 
                 "  CDC enable rNum: %d, DCC control rNum: %d, "
                 " Sensor nRum: %d, RailCom rNum: %d\n",
                 rNumEnable, rNumControl, rNumSense, rNumUartRx );
}

//----------------------------------------------------------------------------------------
// Print out the DCC Track status.
//
//----------------------------------------------------------------------------------------
void LcsBlockTrack::printBlockTrackStatus( ) {

    usbIoPrintf( CDC_USB_CONSOLE, "DccTrack: " );

    if ( options & DT_OPT_SERVICE_MODE )  
        usbIoPrintf( CDC_USB_CONSOLE, "PROG\n" );
    else                                        
        usbIoPrintf( CDC_USB_CONSOLE, "MAIN\n" );

    usbIoPrintf( CDC_USB_CONSOLE, ", Track flags: ( 0x%x ) -> ", flags );

    if ( flags & DT_F_SETUP_ERROR ) 
        usbIoPrintf( CDC_USB_CONSOLE, "SetupError " );
    
    if ( flags & DT_F_POWER_ON         ) 
        usbIoPrintf( CDC_USB_CONSOLE, "PowerOn " );

    if ( flags & DT_F_POWER_OVERLOAD ) 
        usbIoPrintf( CDC_USB_CONSOLE, "PowerOverload " );

    if ( flags & DT_F_ACC_DETECT_ON ) 
        usbIoPrintf( CDC_USB_CONSOLE, "AccDetectOn " );

    if ( flags & DT_F_CUTOUT_ON ) 
        usbIoPrintf( CDC_USB_CONSOLE, "CutoutOn " );
    
    if ( flags & DT_F_RAILCOM_ON ) 
        usbIoPrintf( CDC_USB_CONSOLE, "RailcomOn " );
    
    if ( flags & DT_F_SETUP_ERROR ) 
        usbIoPrintf( CDC_USB_CONSOLE, "ConfigError " );

    if ( flags & DT_F_POWER_SAMPLE_PENDING ) 
        usbIoPrintf( CDC_USB_CONSOLE, "SamplePending " );

    if ( flags & DT_F_DCC_PACKET_PENDING ) 
        usbIoPrintf( CDC_USB_CONSOLE, "PacketPending " );

    if ( flags & DT_F_RAILCOM_MSG_PENDING ) 
        usbIoPrintf( CDC_USB_CONSOLE, "RailComMsgPending " );

    if ( flags & DT_F_LOG_ENABLED ) 
        usbIoPrintf( CDC_USB_CONSOLE, "LogEnabled " );

    if ( flags & DT_F_LOG_ACTIVE ) 
        usbIoPrintf( CDC_USB_CONSOLE, "LogActive " );

    usbIoPrintf( CDC_USB_CONSOLE, "\n" );

    usbIoPrintf( CDC_USB_CONSOLE, 
                 "Power consumption (RMS): %d\n", 
                 getRMSCurrent( ));

    usbIoPrintf( CDC_USB_CONSOLE, "\n" );
}
