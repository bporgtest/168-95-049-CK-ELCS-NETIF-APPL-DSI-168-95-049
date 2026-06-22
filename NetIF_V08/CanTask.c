//*****************************************************************************
//
// can.c -  CAN Routines for LM3S8962
//
// Functions included here:
//   FIFO_PUSH() - push message into FIFO
//   FIFO_POP() - pop message from FIFO
//   FIFO_FLUSH() - dump all messages from FIFO
//   CANIntHandler() - The CAN controller interrupt handler.
//   CAN_TASK_INIT() - initialize CAN hardware/software
//   CAN_SEND_NC1() - format and send NC1 status message
//   CAN_SEND() - send message (with debug printout)
//   CAN_TASK_UPDATE() - process CAN messages
//   can_cmd() - CAN console command handler.
//   CAN_SHOW_STAT() - show CAN task status values
//   CAN_decode_ec1() - decode and process received EC1 msg
//   CAN_SHW_EC1_STATUS() - display EC1 status values
//   CAN_CLEAR_EC1()  -  clear EC1 status data
//   CAN_DECODE_EC2()  -  decode EC2 Version pkt
//   CAN_EC2_CLEAR() - clear EC2 data values
//   CAN_DECODE_DB1()  -  Decode and process DB1 DIB status pkt
//   CAN_CLEAR_DB1() - clear DB1 data values
//   CAN_FLUSH_DB1_FIFO() - flush DB1 RX FIFO's
//   CAN_DECODE_DB2()  -  Decode and process DB2 message
//   CAN_CLEAR_DB2() - clear DB2 data values
//   CAN_DECODE_DB3()  -  decode DB3 DIB Version pkt
//   CAN_CLEAR_DB3() - clear DB3 data values
//   CAN_DECODE_DB4()  -  Decode and Process DB4 Message
//   CAN_CLEAR_DB4() - clear DB4 data values
//   CAN_SEND_NC8_ACT() - send NC8 Action Message
//   CAN_DECOCE_EC8() - decode EC8 action response message
//   CAN_ACT_IDLE() - true when OK to send ACT message
//   CAN_ACT_WAIT() - wait for ACT cmd to complete
//   CAN_SET_VERS() - save version data
//   CAN_RST_DS()  - Reset Display
//   CAN_GET_DS_VER()  - read Version from DS
//   CAN_SEND_NC9()  - send ACTION message to Display
//   CAN_DECODE_DS4() -  decode and process CAN Act responses from DS
//
//*****************************************************************************

#include <stdlib.h>

#include "inc/hw_ints.h"
#include "inc/hw_memmap.h"
#include "inc/hw_can.h"
#include "inc/hw_types.h"
#include "driverlib/can.h"
#include "driverlib/debug.h"
#include "driverlib/gpio.h"
#include "driverlib/interrupt.h"
#include "driverlib/sysctl.h"
#include "NetIF.h"
#include "ConsoleTask.h"
#include "Dib.h"

#define CAN_C
#include "CanTask.h"
#undef  CAN_C

#if !defined(LOWBYTE)
  #define LOWBYTE(word)   ((unsigned char)( (word)&0xFF) )
  #define HIGHBYTE(word)  (LOWBYTE( (word)>>8 ) )
#endif

extern unsigned short rotsw;
extern volatile unsigned long gul_TickFlag;


//*****************************************************************************
//
//  CAN Data Values
//
//*****************************************************************************

#define   NC1_ID       0x201   /* Net Control Status */
#define   NC2_ID       0x202   /* Net Control Version data */
#define   NC3_ID       0x203   /* TDS Heartbeat */
#define   NC4_ID       0x204   /* EC Cmd Response */
#define   NC8_ID       0x208   /* NC Action Request to EC */
#define   NC9_ID       0x209   /* NC Action Request to DS */
#define   EC1_ID       0x301   /* ELCS Status */
#define   EC2_ID       0x302   /* ELCS Version data */
#define   EC3_ID       0x303   /* NC Action cmd response */
#define   EC8_ID       0x308   /* ELCS Action cmd to NC */
#define   EC9_ID       0x309   /* ELCS Action cmd to DS */
#define   DB1_BASE_ID  0x401   /* DIB Status ch:0-F */
#define   DB2_BASE_ID  0x402   /* DIB Config ch:0-F */
#define   DB3_BASE_ID  0x403   /* DIB Version ch:0-F */
#define   DB4_BASE_ID  0x404   /* DIB Name ch:0-F */
#define   DS1_ID       0x501   /* Display Status */
#define   DS2_ID       0x502   /* Display version */
#define   DS3_ID       0x503   /* EC Cmd response */
#define   DS4_ID       0x504   /* NC Cmd response */


// Define FIFO Structures to hold several RX messages
typedef struct
{
    unsigned long id;     // CAN Object RX ID
    unsigned long len;    // # of bytes in msg
    unsigned char buf[8]; // Rx data values
}
tCAN_RX_MSG;

#define  NUM_FIFO_MSG   32    // must be power of 2 (2, 4, 8, 16 etc)
typedef struct
{
    tCAN_RX_MSG msg[NUM_FIFO_MSG];
    unsigned long head;
    unsigned long tail;
}
tCAN_RX_FIFO;



// Object 1 is used for all TX messages
tCANMsgObject   Tx_MsgObj;    // holds Object configuration
unsigned char Can_Tx_Buf[8];       // Holds Object data
unsigned short Can_Tx_Busy;    // True when TX in process
unsigned short Can_Tx_Cnt;     // number of messages sent
unsigned short Can_Tx_Tmr;     // timeout timer

// Action Message control values
unsigned short Can_Act_Busy;   // 1=Action Cmd is waiting for response
unsigned short Can_Act_Tmr;    // Act Cmd Response timeout timer
unsigned short Can_Act_Cmd;    // Act Cmd value in process

// Object 2 is used for RX EC1 (0x301)
tCANMsgObject  EC1_MsgObj;    // holds Object configuration
unsigned char EC1_Buf[8];      // Holds Object data
unsigned short EC1_Rx_Rdy;     // True if Msg has been received
unsigned short EC1_Rx_Cnt;     // number of messages received
unsigned short EC1_Ovr_Cnt;    // Message Overrun count
unsigned short EC1_Tmr;        // Rx Msg timeout timer (x10ms)
unsigned short EC1_ok;         // Rx OK flag
#define  CAN_EC1_RX_TMOUT   100  // x10msec = 1.0 Sec

// Object 3 is used for RX EC2 (0x302)
tCANMsgObject   EC2_MsgObj;    // holds Object configuration
unsigned char EC2_Buf[8];      // Holds Object data
unsigned short EC2_Rx_Rdy;     // True if Msg has been received
unsigned short EC2_Rx_Cnt;     // number of messages received
unsigned short EC2_Ovr_Cnt;    // Message Overrun count
unsigned short EC2_Tmr;        // Rx Msg timeout timer (x10ms)
unsigned short EC2_ok;         // Rx OK flag
#define  CAN_EC2_RX_TMOUT   200  // x10msec = 2.0 Sec

// Object 4 is used for RX EC3 (0x303)
tCANMsgObject   EC3_MsgObj;    // holds Object configuration
unsigned char EC3_Buf[8];      // Holds Object data
unsigned short EC3_Rx_Rdy;     // True if Msg has been received
unsigned short EC3_Rx_Cnt;     // number of messages received
unsigned short EC3_Ovr_Cnt;    // Message Overrun count

// Object 5 is used for RX EC8 (0x308)
tCANMsgObject   EC8_MsgObj;    // holds Object configuration
unsigned char EC8_Buf[8];      // Holds Object data
unsigned short EC8_Rx_Rdy;     // True if Msg has been received
unsigned short EC8_Rx_Cnt;     // number of messages received
unsigned short EC8_Ovr_Cnt;    // Message Overrun count

// Object 6 is used for RX DBx1 (0x4x1)
tCANMsgObject  DB1_MsgObj;    // holds Object configuration
unsigned char DB1_Buf[8];      // Holds Object data
unsigned short DB1_Rx_Rdy;     // True if Msg has been received
unsigned short DB1_Ovr_Cnt;    // Message Overrun count
unsigned short DB1_Rx_Cnt[NUM_DIB_CH];    // number of messages received
unsigned short DB1_ok[NUM_DIB_CH];
unsigned short DB1_timer[NUM_DIB_CH];
#define  CAN_DB1_RX_TMOUT   100  // x10msec = 1.0 Sec
unsigned short DB1_fifo_Ovr_Cnt;  // FIFO overrun count
unsigned short DB1_fifo_full;    // 1=fifo overflow

// FIFO to hold several messages
tCAN_RX_FIFO  db1_rx_fifo;

// Object 7 is used for RX DBx2 (0x4x2)
tCANMsgObject   DB2_MsgObj;    // holds Object configuration
unsigned char DB2_Buf[8];      // Holds Object data
unsigned short DB2_Rx_Rdy;     // True if Msg has been received
unsigned short DB2_Ovr_Cnt;    // Message Overrun count
unsigned short DB2_Rx_Cnt[NUM_DIB_CH];    // number of messages received
unsigned short DB2_ok[NUM_DIB_CH];
unsigned short DB2_timer[NUM_DIB_CH];
#define  CAN_DB2_RX_TMOUT   100  // x10msec = 1.0 Sec
unsigned short DB2_fifo_Ovr_Cnt;  // FIFO overrun count
unsigned short DB2_fifo_full;    // 1=fifo overflow

// FIFO to hold several messages
tCAN_RX_FIFO  db2_rx_fifo;

// Object 8 is used for RX DBx3 (0x4x3)
tCANMsgObject   DB3_MsgObj;    // holds Object configuration
unsigned char DB3_Buf[8];      // Holds Object data
unsigned short DB3_Rx_Rdy;     // True if Msg has been received
unsigned short DB3_Ovr_Cnt;    // Message Overrun count
unsigned short DB3_Rx_Cnt[NUM_DIB_CH];    // number of messages received
unsigned short DB3_ok[NUM_DIB_CH];
unsigned short DB3_timer[NUM_DIB_CH];
#define  CAN_DB3_RX_TMOUT   100  // x10msec = 1.0 Sec
unsigned short DB3_fifo_Ovr_Cnt;  // FIFO overrun count
unsigned short DB3_fifo_full;    // 1=fifo overflow

// FIFO to hold several messages
tCAN_RX_FIFO  db3_rx_fifo;

// Object 9 is used for RX DBx4 (0x4x4)
tCANMsgObject   DB4_MsgObj;    // holds Object configuration
unsigned char DB4_Buf[8];      // Holds Object data
unsigned short DB4_Rx_Rdy;     // True if Msg has been received
unsigned short DB4_Ovr_Cnt;    // Message Overrun count
unsigned short DB4_Rx_Cnt[NUM_DIB_CH];    // number of messages received
unsigned short DB4_ok[NUM_DIB_CH];
unsigned short DB4_timer[NUM_DIB_CH];
#define  CAN_DB4_RX_TMOUT   100  // x10msec = 1.0 Sec
unsigned short DB4_fifo_Ovr_Cnt;  // FIFO overrun count
unsigned short DB4_fifo_full;    // 1=fifo overflow

// FIFO to hold several messages
tCAN_RX_FIFO  db4_rx_fifo;

// Object 10 is used for RX DS4_ID (0x504)  // Display Action Response
tCANMsgObject  DS4_MsgObj;     // holds Object configuration
unsigned char DS4_Buf[8];      // Holds Object data
volatile unsigned short DS4_Rx_Rdy;     // True if Msg has been received
unsigned short DS4_Rx_Cnt;     // number of messages received
unsigned short DS4_Ovr_Cnt;    // Message Overrun count
unsigned short DS4_Tmr;        // Rx Msg timeout timer (x10ms)
unsigned short DS4_ok;         // Rx OK flag

// volatile unsigned Can_Tick_Flag;   // set every 10msec in timer IRQ

// Object 11 is used for RX DBx18 (0x481-4F1)
tCANMsgObject  DB18_MsgObj;    // holds Object configuration
unsigned char DB18_Buf[8];      // Holds Object data
unsigned short DB18_Rx_Rdy;     // True if Msg has been received
unsigned short DB18_Ovr_Cnt;    // Message Overrun count
unsigned short DB18_Rx_Cnt[NUM_DIB_CH];    // number of messages received
#define  CAN_DB1_RX_TMOUT   100  // x10msec = 1.0 Sec
unsigned short DB18_fifo_Ovr_Cnt;  // FIFO overrun count
unsigned short DB18_fifo_full;    // 1=fifo overflow

// FIFO to hold several messages
tCAN_RX_FIFO  db18_rx_fifo;



//---------------------------------------------------
// FIFO_PUSH() - push message into FIFO
//
// This function is called by the CAN ISR after just
// retrieving an RX message from the CAN controller,
// which is stored in the message object: pMsgObject.
//
// The message data is here copied into the FIFO buffer
// structure:  pRxFifo.
//
// Note: if the fifo is full, then don't store
//       and return FULL flag.
//---------------------------------------------------
unsigned short fifo_push(tCAN_RX_FIFO *pRxFifo, tCANMsgObject *pMsgObject)
{
    unsigned int head;
    unsigned int next_head;
    unsigned int i;
    unsigned char *pbuf;

    head = pRxFifo->head;

    // check if buffer is already full
    next_head = (head+1)&(NUM_FIFO_MSG-1);
    if(next_head == pRxFifo->tail)
        return(1);   // FULL - don't store

    // Copy RX ID, Length and data into fifo
    pRxFifo->msg[head].id = pMsgObject->ulMsgID;
    pRxFifo->msg[head].len = pMsgObject->ulMsgLen;
    pbuf = pMsgObject->pucMsgData;
    for(i=0; i<8; i++){
        pRxFifo->msg[head].buf[i] = *pbuf++;
    }

    // Advance Head Ptr
    pRxFifo->head = next_head;
    return(0);  // not full

}

//---------------------------------------------------
// FIFO_POP() - pop message from FIFO
//
// This function is called from the main thread
// to pull messages from the RX FIFO queue: pRxFifo.
//
// The message data is here copied from the FIFO into
// the MsgObj:  pMsgObject.
//
// If no messages are available, then nothing is copied.
//---------------------------------------------------
void fifo_pop(tCAN_RX_FIFO *pRxFifo, tCAN_RX_MSG *pRxMsg)
{
    unsigned int tail;

    if(pRxFifo->tail != pRxFifo->head){  // not empty
        tail = pRxFifo->tail;

        // Copy entire message
        *pRxMsg = pRxFifo->msg[tail];

        // Advance tail Ptr
        pRxFifo->tail = (tail+1) &  (NUM_FIFO_MSG-1);
    }
}


//---------------------------------------------------
// FIFO_FLUSH() - dump all messages from FIFO
//
// This function will flush all messages from
// RX fifo.
//---------------------------------------------------
void fifo_flush(tCAN_RX_FIFO *pRxFifo)
{
    pRxFifo->tail = pRxFifo->head;
}



//*****************************************************************************
//
// The error routine that is called if the driver library encounters an error.
//
//*****************************************************************************
#ifdef DEBUG
void
__error__(char *pcFilename, unsigned long ulLine)
{
}
#endif

//*****************************************************************************
//
// CANIntHandler() - The CAN controller interrupt handler.
//
//*****************************************************************************
void
CANIntHandler(void)
{
    unsigned long ulStatus;

    //
    // Find the cause of the interrupt, if it is a status interrupt then just
    // acknowledge the interrupt by reading the status register.
    //
    ulStatus = CANIntStatus(CAN0_BASE, CAN_INT_STS_CAUSE);

    switch(ulStatus)
    {

        case 1:  // TX is complete
            Can_Tx_Busy = 0;   // clear busy flag
            break;

        case 2:  // RX EC1 (0x301)
            CANMessageGet(CAN0_BASE, 2, &EC1_MsgObj, 1);
            EC1_Rx_Rdy = 1;
            break;

        case 3:  // RX EC2 (0x302)
            CANMessageGet(CAN0_BASE, 3, &EC2_MsgObj, 1);
            EC2_Rx_Rdy = 1;
            break;

        case 4:  // RX EC3 (0x303)
            CANMessageGet(CAN0_BASE, 4, &EC3_MsgObj, 1);
            EC3_Rx_Rdy = 1;
            break;

        case 5:  // RX EC8 (0x308)
            CANMessageGet(CAN0_BASE, 5, &EC8_MsgObj, 1);
            EC8_Rx_Rdy = 1;
            break;

        case 6:  // RX DBx1 (0x401-471)
            CANMessageGet(CAN0_BASE, 6, &DB1_MsgObj, 1);
            // push data into RX FIFO
            if(fifo_push(&db1_rx_fifo, &DB1_MsgObj))
                DB1_fifo_full = 1;
            DB1_Rx_Rdy = 1;
            break;

        case 7:  // RX DBx2 (0x4x2)
            CANMessageGet(CAN0_BASE, 7, &DB2_MsgObj, 1);
            // push data into RX FIFO
            if(fifo_push(&db2_rx_fifo, &DB2_MsgObj))
                DB2_fifo_full = 1;
            DB2_Rx_Rdy = 1;
            break;

        case 8:  // RX DBx3 (0x4x3)
            CANMessageGet(CAN0_BASE, 8, &DB3_MsgObj, 1);
            // push data into RX FIFO
            if(fifo_push(&db3_rx_fifo, &DB3_MsgObj))
                DB3_fifo_full = 1;
            DB3_Rx_Rdy = 1;
            break;

        case 9:  // RX DBx4 (0x4x4)
            CANMessageGet(CAN0_BASE, 9, &DB4_MsgObj, 1);
            // push data into RX FIFO
            if(fifo_push(&db4_rx_fifo, &DB4_MsgObj))
                DB4_fifo_full = 1;
            DB4_Rx_Rdy = 1;
            break;

        case 10:  // RX DS4 (0x504)
            CANMessageGet(CAN0_BASE, 10, &DS4_MsgObj, 1);
            DS4_Rx_Rdy = 1;
            break;

        case 11:  // RX DBx1 (0x481-4F1)
            CANMessageGet(CAN0_BASE, 11, &DB18_MsgObj, 1);
            // push data into RX FIFO
            if(fifo_push(&db18_rx_fifo, &DB18_MsgObj))
                DB18_fifo_full = 1;
            DB18_Rx_Rdy = 1;
            break;

        default:
            // Read Status register to clear status interrupt
            CANStatusGet(CAN0_BASE, CAN_STS_CONTROL);
            break;
    }

    //
    // Acknowledge the CAN controller interrupt has been handled.
    //
    CANIntClear(CAN0_BASE, ulStatus);
}



//*****************************************************************************
//
// CAN_TASK_INIT() - initialize CAN hardware/software
//
//*****************************************************************************
void
can_task_init(void)
{
    unsigned ch;

    //
    // Configure CAN0 Pins.
    //
    SysCtlPeripheralEnable(SYSCTL_PERIPH_GPIOD);
    GPIOPinTypeCAN(GPIO_PORTD_BASE, GPIO_PIN_0 | GPIO_PIN_1);

    //
    // Enable the CAN controller.
    //
    SysCtlPeripheralEnable(SYSCTL_PERIPH_CAN0);

    //
    // Reset the state of all the message object and the state of the CAN
    // module to a known state.
    //
    CANInit(CAN0_BASE);

    //
    // Configure the bit rate for the CAN device, the clock rate to the CAN
    // controller is fixed at 8MHz for this class of device and the bit rate is
    // set to CAN_BITRATE.
    //
    CANBitRateSet(CAN0_BASE, 8000000, 250000);

    //
    // Take the CAN0 device out of INIT state.
    //
    CANEnable(CAN0_BASE);


    // Object 1 is used for TX
    Tx_MsgObj.ulMsgID = NC1_ID;    // 0x201
    Tx_MsgObj.ulMsgIDMask = 0;
    Tx_MsgObj.ulFlags = MSG_OBJ_TX_INT_ENABLE;
    Tx_MsgObj.ulMsgLen = 8;
    Tx_MsgObj.pucMsgData = Can_Tx_Buf;
    Can_Tx_Busy = 0;
    Can_Tx_Cnt = 0;
    // Don't Set until ready to transmit

    // Object 2 is used for RX EC1  // 0x301
    EC1_MsgObj.ulMsgID = EC1_ID;    // 0x301
    EC1_MsgObj.ulMsgIDMask = 0;
    EC1_MsgObj.ulFlags = MSG_OBJ_RX_INT_ENABLE;
    EC1_MsgObj.ulMsgLen = 8;
    EC1_MsgObj.pucMsgData = EC1_Buf;
    EC1_Rx_Rdy = 0;
    EC1_Rx_Cnt =  0;
    EC1_Ovr_Cnt = 0;
    EC1_ok = 0;
    CANMessageSet(CAN0_BASE, 2, &EC1_MsgObj, MSG_OBJ_TYPE_RX);
    can_clear_ec1();

    // Object 3 is used for RX EC2  // 0x302
    EC2_MsgObj.ulMsgID = EC2_ID;    // 0x302
    EC2_MsgObj.ulMsgIDMask = 0;
    EC2_MsgObj.ulFlags = MSG_OBJ_RX_INT_ENABLE;
    EC2_MsgObj.ulMsgLen = 8;
    EC2_MsgObj.pucMsgData = EC2_Buf;
    EC2_Rx_Rdy = 0;
    EC2_Rx_Cnt =  0;
    EC2_Ovr_Cnt = 0;
    CANMessageSet(CAN0_BASE, 3, &EC2_MsgObj, MSG_OBJ_TYPE_RX);
    can_clear_ec2();

    // Object 4 is used for RX EC3  // 0x303
    EC3_MsgObj.ulMsgID = EC3_ID;    // 0x303
    EC3_MsgObj.ulMsgIDMask = 0;
    EC3_MsgObj.ulFlags = MSG_OBJ_RX_INT_ENABLE;
    EC3_MsgObj.ulMsgLen = 8;
    EC3_MsgObj.pucMsgData = EC3_Buf;
    EC3_Rx_Rdy = 0;
    EC3_Rx_Cnt =  0;
    EC3_Ovr_Cnt = 0;
    CANMessageSet(CAN0_BASE, 4, &EC3_MsgObj, MSG_OBJ_TYPE_RX);

    // Object 5 is used for RX EC8  // 0x308
    EC8_MsgObj.ulMsgID = EC8_ID;    // 0x308
    EC8_MsgObj.ulMsgIDMask = 0;
    EC8_MsgObj.ulFlags = MSG_OBJ_RX_INT_ENABLE;
    EC8_MsgObj.ulMsgLen = 8;
    EC8_MsgObj.pucMsgData = EC8_Buf;
    EC8_Rx_Rdy = 0;
    EC8_Rx_Cnt =  0;
    EC8_Ovr_Cnt = 0;
    CANMessageSet(CAN0_BASE, 5, &EC8_MsgObj, MSG_OBJ_TYPE_RX);

    // Object 6 is used for RX DB1  // 0x401-471
    DB1_MsgObj.ulMsgID = DB1_BASE_ID;    // 0x401
    DB1_MsgObj.ulMsgIDMask = 0x78F;  // mask ch #
    DB1_MsgObj.ulFlags = MSG_OBJ_RX_INT_ENABLE + MSG_OBJ_USE_ID_FILTER;
    DB1_MsgObj.ulMsgLen = 8;
    DB1_MsgObj.pucMsgData = DB1_Buf;
    DB1_Rx_Rdy = 0;
    DB1_Ovr_Cnt = 0;
    CANMessageSet(CAN0_BASE, 6, &DB1_MsgObj, MSG_OBJ_TYPE_RX);
    for(ch=0; ch<NUM_DIB_CH; ch++){
        DB1_Rx_Cnt[ch] = 0;
        DB1_ok[ch] = 0;
        can_clear_db1(ch);
    }

    // Object 7 is used for RX DB2  // 0x4x2
    DB2_MsgObj.ulMsgID = DB2_BASE_ID;    // 0x4x2
    DB2_MsgObj.ulMsgIDMask = 0x70F;  // mask ch #
    DB2_MsgObj.ulFlags = MSG_OBJ_RX_INT_ENABLE + MSG_OBJ_USE_ID_FILTER;
    DB2_MsgObj.ulMsgLen = 8;
    DB2_MsgObj.pucMsgData = DB2_Buf;
    DB2_Rx_Rdy = 0;
    DB2_Ovr_Cnt = 0;
    CANMessageSet(CAN0_BASE, 7, &DB2_MsgObj, MSG_OBJ_TYPE_RX);
    for(ch=0; ch<NUM_DIB_CH; ch++){
        DB2_Rx_Cnt[ch] = 0;
        DB2_ok[ch] = 0;
        can_clear_db2(ch);
    }

    // Object 8 is used for RX DB3  // 0x4x3
    DB3_MsgObj.ulMsgID = DB3_BASE_ID;    // 0x4x3
    DB3_MsgObj.ulMsgIDMask = 0x70F;  // mask ch #
    DB3_MsgObj.ulFlags = MSG_OBJ_RX_INT_ENABLE + MSG_OBJ_USE_ID_FILTER;
    DB3_MsgObj.ulMsgLen = 8;
    DB3_MsgObj.pucMsgData = DB3_Buf;
    DB3_Rx_Rdy = 0;
    DB3_Ovr_Cnt = 0;
    CANMessageSet(CAN0_BASE, 8, &DB3_MsgObj, MSG_OBJ_TYPE_RX);
    for(ch=0; ch<NUM_DIB_CH; ch++){
        DB3_Rx_Cnt[ch] = 0;
        DB3_ok[ch] = 0;
        can_clear_db3(ch);
    }

    // Object 9 is used for RX DB4  // 0x4x4
    DB4_MsgObj.ulMsgID = DB4_BASE_ID;    // 0x4x4
    DB4_MsgObj.ulMsgIDMask = 0x70F;  // mask ch #
    DB4_MsgObj.ulFlags = MSG_OBJ_RX_INT_ENABLE + MSG_OBJ_USE_ID_FILTER;
    DB4_MsgObj.ulMsgLen = 8;
    DB4_MsgObj.pucMsgData = DB4_Buf;
    DB4_Rx_Rdy = 0;
    DB4_Ovr_Cnt = 0;
    CANMessageSet(CAN0_BASE, 9, &DB4_MsgObj, MSG_OBJ_TYPE_RX);
    for(ch=0; ch<NUM_DIB_CH; ch++){
        DB4_Rx_Cnt[ch] = 0;
        DB4_ok[ch] = 0;
        can_clear_db4(ch);
    }

    // Object 10 is used for RX DS3  // 0x503
    DS4_MsgObj.ulMsgID = DS4_ID;    // 0x503
    DS4_MsgObj.ulMsgIDMask = 0;
    DS4_MsgObj.ulFlags = MSG_OBJ_RX_INT_ENABLE;
    DS4_MsgObj.ulMsgLen = 8;
    DS4_MsgObj.pucMsgData = DS4_Buf;
    DS4_Rx_Rdy = 0;
    DS4_Rx_Cnt =  0;
    DS4_Ovr_Cnt = 0;
    CANMessageSet(CAN0_BASE, 10, &DS4_MsgObj, MSG_OBJ_TYPE_RX);

    // Object 11 is used for RX DB18  // 0x481-4F1
    DB18_MsgObj.ulMsgID = DB1_BASE_ID+0x80;    // 0x481
    DB18_MsgObj.ulMsgIDMask = 0x78F;  // mask ch #
    DB18_MsgObj.ulFlags = MSG_OBJ_RX_INT_ENABLE + MSG_OBJ_USE_ID_FILTER;
    DB18_MsgObj.ulMsgLen = 8;
    DB18_MsgObj.pucMsgData = DB18_Buf;
    DB18_Rx_Rdy = 0;
    DB18_Ovr_Cnt = 0;
    CANMessageSet(CAN0_BASE, 11, &DB18_MsgObj, MSG_OBJ_TYPE_RX);

    //
    // Enable interrupts from CAN controller.
    //
    CANIntEnable(CAN0_BASE, CAN_INT_MASTER | CAN_INT_ERROR);

    //
    // Enable interrupts for the CAN in the NVIC.
    //
    IntEnable(INT_CAN0);

    // can_verbose = 2;

}

/*
|----------------------------------------------------------------
|  CAN_SEND_NC1() - format and send NC1 status message
|
|  NC1 summary:
|    Byte 0: NC State
|    Byte 1: NC Error
|    Byte 2: ROTSW
|    Byte 3: LINK
|    Byte 4:
|    Byte 5:
|    Byte 6: <spare>
|    Byte 7: <spare>
|
|
|  NC1 packet format:
|    Byte 0: NC State
|         bits 0.3-0.0:  NC State Code:
|                        0=Init
|                        1=IDLE (no EC Comm)
|                        2=RUN (EC Comm OK)
|         bit 0.4 [0x10] = <RESV>
|         bit 0.5 [0x20] = <RESV>
|         bit 0.6 [0x40] = <RESV>
|         bit 0.7 [0x80] = <RESV>
|
|    Byte 1: NC Error Code
|         bits 1.3-1.0:  NC Error Code
|                        0 = no error
|                        <all others are TBD>
|         bit 1.4 [0x10] = <RESV>
|         bit 1.5 [0x20] = <RESV>
|         bit 1.6 [0x40] = <RESV>
|         bit 1.7 [0x80] = <RESV>
|
|    Byte 2: ROTSW
|         bits 2.3-2.0: ROTSW (0-9)
|                       0 = normal
|                       9 = BOOT
|
|         bit 2.4 [0x10] = <RESV>
|         bit 2.5 [0x20] = <RESV>
|         bit 2.6 [0x40] = <RESV>
|         bit 2.7 [0x80] = <RESV>
|
|    Byte 3: LINK
|         Bits 3.3-3.0: LINK state
|                        0 = TDS_LINK_NONE
|                        1 = TDS_LINK_INIT
|                        2 = TDS_LINK_OK
|                        3 = TDS_LINK_FAULT
|
|         bit 3.4 [0x10] =
|         bit 3.5 [0x20] =
|         bit 3.6 [0x40] =
|         bit 3.7 [0x80] =
|
|    Byte 4:  <RESV>
|    Byte 5:  <RESV>
|    Byte 6:  <RESV>
|    Byte 7:  <RESV>
|
|----------------------------------------------------------------
*/
unsigned short can_send_nc1(void)
{
    if(Can_Tx_Busy)
        return(0);

    Tx_MsgObj.ulMsgID = NC1_ID;    // 0x201
    Can_Tx_Buf[0] = nc_state & 0x0F;
    Can_Tx_Buf[1] = nc_error & 0x0F;
    Can_Tx_Buf[2] = rotsw & 0x0F;
    Can_Tx_Buf[3] = tds_link & 0x0F;
    Can_Tx_Buf[4] = 0;
    Can_Tx_Buf[5] = 0;
    Can_Tx_Buf[6] = 0;
    Can_Tx_Buf[7] = 0;

    can_send();
    return(1);
}


/*
|----------------------------------------------------------------
|  CAN_SEND() - send message (with debug printout)
|----------------------------------------------------------------
*/
void can_send(void)
{
    unsigned short i;

    Can_Tx_Busy = 1;

    Can_Tx_Tmr = 0;
    Can_Tx_Cnt++;
    if(Can_Tx_Cnt > 999)
        Can_Tx_Cnt = 0;

    // Note: there seems some problem with the driverlib in that occasionally an RX IRQ collides with
    //       this TX function and the TX gets dropped.   TX uses IF1 and RX uses IR2, so it should be
    //       clean.  However the problem still occurs and disabling interrupts seems to remedy the problem...
    IntMasterDisable();
//    GPIOPinWrite(GPIO_PORTB_BASE, GPIO_PIN_1, GPIO_PIN_1);
    CANMessageSet(CAN0_BASE, 1, &Tx_MsgObj, MSG_OBJ_TYPE_TX);
    IntMasterEnable();

    if(can_verbose > 4){
        log_printf("CAN NC%X TX [%3u] ID:%03X        BCnt:%u Dat:",
                Tx_MsgObj.ulMsgID&0x00F, Can_Tx_Cnt, Tx_MsgObj.ulMsgID, Tx_MsgObj.ulMsgLen);
        for(i=0; i<Tx_MsgObj.ulMsgLen; i++){
            console_printf(" %02X", Can_Tx_Buf[i]);
        }
    }

}


/*
|----------------------------------------------------------------
|  CAN_TASK_UPDATE() - process CAN messages
|
|  This function is called periodically from the main loop
|  to process received CAN messages and to send periodic
|  CAN messages.
|
|  Call every 10msec.
|----------------------------------------------------------------
*/
void can_task_update(void)
{
    static unsigned short tx_tmr = 0;
    static unsigned short can_boff = 0;
    static unsigned short can_busoff_timer = 0;
    unsigned short i;
    unsigned ch;
    unsigned long can_stat;
    tCAN_RX_MSG   RxMsg;


    // Print any received message
    if(EC1_Rx_Rdy){
        if(++EC1_Rx_Cnt > 9999)
            EC1_Rx_Cnt = 0;

        if(can_verbose > 4) {
            log_printf("CAN EC1 RX [%3u] Ovr:%u ID:%03X BCnt:%u Dat:",
                    EC1_Rx_Cnt, EC1_Ovr_Cnt, EC1_MsgObj.ulMsgID, EC1_MsgObj.ulMsgLen);
            for(i=0; i<EC1_MsgObj.ulMsgLen; i++){
                console_printf(" %02X", EC1_Buf[i]);
            }
        }

        if(EC1_MsgObj.ulMsgID == EC1_ID){
            // decode and process message
            can_decode_ec1(EC1_Buf);

            // Update Timeout timer
            EC1_Tmr = 0;
            if(!EC1_ok){
                EC1_ok = 1;
                if(can_verbose >= 1)
                    log_printf("EC1 OK");
            }
        }
        else {
            log_printf("*** CAN EC1 RX - Bad ID:%02X", EC1_MsgObj.ulMsgID);
        }
        EC1_Rx_Rdy = 0;
    }
    else {  // check for timeout
        if(EC1_ok){
            EC1_Tmr++;
            if(EC1_Tmr > CAN_EC1_RX_TMOUT){
                EC1_ok = 0;
                can_clear_ec1();

                if(can_verbose >= 1)
                    log_printf("EC1 timeout");
            }
        }
    }



    // Handle EC2 Version message
    if(EC2_Rx_Rdy){

        if(++EC2_Rx_Cnt > 9999)
            EC2_Rx_Cnt = 0;

        if(can_verbose > 4) {
            log_printf("CAN EC2 RX [%3u] Ovr:%u ID:%03X BCnt:%u Dat:",
                EC2_Rx_Cnt, EC2_Ovr_Cnt, EC2_MsgObj.ulMsgID, EC2_MsgObj.ulMsgLen);
            for(i=0; i<EC2_MsgObj.ulMsgLen; i++){
                console_printf(" %02X", EC2_Buf[i]);
            }
        }

        if(EC2_MsgObj.ulMsgID == EC2_ID){
            can_decode_ec2(EC2_Buf);

            if(!EC2_ok){
                EC2_ok = 1;
                if(can_verbose >= 1)
                    log_printf("EC2 OK");
            }
            EC2_Tmr = 0;
        }
        else {
            log_printf("*** CAN EC2 RX - Bad ID:%02X", EC2_MsgObj.ulMsgID);
        }
        EC2_Rx_Rdy = 0;
    }
    else {  // check for timeout
        if(EC2_ok){
            EC2_Tmr++;
            if(EC2_Tmr > CAN_EC2_RX_TMOUT){
                EC2_ok = 0;
                can_clear_ec2();

                if(can_verbose >= 1)
                    log_printf("EC2 timeout");
            }
        }
    }

    if(EC3_Rx_Rdy){
        if(++EC3_Rx_Cnt > 9999)
            EC3_Rx_Cnt = 0;

        if(can_verbose > 4) {
            log_printf("CAN EC3 RX [%3u] Ovr:%u ID:%03X BCnt:%u Dat:",
                EC3_Rx_Cnt, EC3_Ovr_Cnt, EC3_MsgObj.ulMsgID, EC3_MsgObj.ulMsgLen);
            for(i=0; i<EC3_MsgObj.ulMsgLen; i++){
                console_printf(" %02X", EC3_Buf[i]);
            }
        }
        EC3_Rx_Rdy = 0;
    }

    if(EC8_Rx_Rdy){   // Action Cmd Response from EC

        if(++EC8_Rx_Cnt > 9999)
            EC8_Rx_Cnt = 0;

        if(can_verbose > 4) {
            log_printf("CAN EC8 RX [%3u] Ovr:%u ID:%03X BCnt:%u Dat:",
                EC8_Rx_Cnt, EC8_Ovr_Cnt, EC8_MsgObj.ulMsgID, EC8_MsgObj.ulMsgLen);
            for(i=0; i<EC8_MsgObj.ulMsgLen; i++){
                console_printf(" %02X", EC8_Buf[i]);
            }
        }

        if(EC8_MsgObj.ulMsgID == EC8_ID){
            can_decode_ec8(EC8_Buf);    // Handle message
            Can_Act_Busy = 0;    /* Action Cmd no longer pending (OK for next) */
        }
        else {
            log_printf("*** CAN EC8 RX - Bad ID:%02X", EC8_MsgObj.ulMsgID);
        }

        EC8_Rx_Rdy = 0;
    }

    // Handle DIB[n] Status Messages
    // Use two FIFO's DB1 0x401-471
    //                DB18 0x481-4F1
    if(DB1_Rx_Rdy){

        // pop msg into local buf
        fifo_pop(&db1_rx_fifo, &RxMsg);

        // decode sending channel SIB 0..F
        ch = (RxMsg.id & 0xF0) >> 4;

        DB1_Rx_Cnt[ch]++;
        if(DB1_Rx_Cnt[ch] > 9999)
            DB1_Rx_Cnt[ch] = 0;

        if(can_verbose > 4) {
            log_printf("CAN DB1 RX [%3u] Ovr:%u ID:%03X BCnt:%u Dat:",
                DB1_Rx_Cnt[ch], DB1_Ovr_Cnt, RxMsg.id, RxMsg.len);
            for(i=0; i<RxMsg.len; i++){
                console_printf(" %02X", RxMsg.buf[i]);
            }
        }

        if((RxMsg.id & 0xF8F) == DB1_BASE_ID){
            DB1_timer[ch] = 0;
            if(!DB1_ok[ch]){
                DB1_ok[ch] = 1;
                if(can_verbose >= 1)
                    log_printf("DB1[%u] OK", ch+1);
            }

            // decode and process message
            can_decode_db1(ch, RxMsg.buf);
        }
        else {
            log_printf("*** CAN DB1 RX - Bad ID:%02X", RxMsg.id);
            DB1_fifo_Ovr_Cnt++;  // FIFO overrun count
        }

        // if fifo is empty, clear ready flag
        if(db1_rx_fifo.head == db1_rx_fifo.tail) {
            DB1_Rx_Rdy = 0;
        }
    }
    if(DB1_fifo_full){
        DB1_fifo_full = 0;
        DB1_fifo_Ovr_Cnt++;  // FIFO overrun count
        log_printf("*** DB1 fifo Overrun count:%u", DB1_fifo_Ovr_Cnt);
    }

    // 2nd FIFO
    if(DB18_Rx_Rdy){

        // pop msg into local buf
        fifo_pop(&db18_rx_fifo, &RxMsg);

        // decode sending channel SIB 0..F
        ch = (RxMsg.id & 0x0F0) >> 4;

        DB1_Rx_Cnt[ch]++;
        if(DB1_Rx_Cnt[ch] > 9999)
            DB1_Rx_Cnt[ch] = 0;

        if(can_verbose > 4) {
            log_printf("CAN DB18 RX [%3u] Ovr:%u ID:%03X BCnt:%u Dat:",
                DB1_Rx_Cnt[ch], DB18_Ovr_Cnt, RxMsg.id, RxMsg.len);
            for(i=0; i<RxMsg.len; i++){
                console_printf(" %02X", RxMsg.buf[i]);
            }
        }

        if((RxMsg.id & 0xF8F) == (DB1_BASE_ID+0x80)){
            DB1_timer[ch] = 0;
            if(!DB1_ok[ch]){
                DB1_ok[ch] = 1;
                if(can_verbose >= 1)
                    log_printf("DB1[%u] OK", ch+1);
            }

            // decode and process message
            can_decode_db1(ch, RxMsg.buf);
        }
        else {
            log_printf("*** CAN DB18 RX - Bad ID:%02X", RxMsg.id);
            DB1_fifo_Ovr_Cnt++;  // FIFO overrun count
        }

        // if fifo is empty, clear ready flag
        if(db18_rx_fifo.head == db18_rx_fifo.tail) {
            DB18_Rx_Rdy = 0;
        }
    }
    if(DB18_fifo_full){
        DB18_fifo_full = 0;
        DB18_fifo_Ovr_Cnt++;  // FIFO overrun count
        log_printf("*** DB18 fifo Overrun count:%u", DB18_fifo_Ovr_Cnt);
    }
    // check for timeouts
    for(ch=0;ch<NUM_DIB_CH;ch++){
        if(DB1_ok[ch]){
            DB1_timer[ch]++;
            if(DB1_timer[ch] > CAN_DB1_RX_TMOUT){
                DB1_ok[ch] = 0;
                can_clear_db1(ch);
                can_clear_db2(ch);
                can_clear_db3(ch);
                can_clear_db4(ch);

                if(can_verbose >= 1)
                    log_printf("DB1[%u] timeout", ch+1);
            }
        }
    }


    // Handle DB2 DIB Config Message
    if(DB2_Rx_Rdy){

        // pop msg into local buf
        fifo_pop(&db2_rx_fifo, &RxMsg);

        // decode sending channel SIB 0..F
        ch = (RxMsg.id & 0xF0) >> 4;

        DB2_Rx_Cnt[ch]++;
        if(DB2_Rx_Cnt[ch] > 9999)
            DB2_Rx_Cnt[ch] = 0;

        if(can_verbose > 4) {
            log_printf("CAN DB2 RX [%3u] Ovr:%u ID:%03X BCnt:%u Dat:",
                DB2_Rx_Cnt[ch], DB2_Ovr_Cnt, RxMsg.id, RxMsg.len);
            for(i=0; i<RxMsg.len; i++){
                console_printf(" %02X", RxMsg.buf[i]);
            }
        }

#if 0
        DB2_timer[ch] = 0;
        if(!DB2_ok[ch]){
            DB2_ok[ch] = 1;
            if(can_verbose >= 1)
                log_printf("DB2[%u] OK", ch+1);
        }
#endif

        if((RxMsg.id & 0xF0F) == DB2_BASE_ID){
            // decode and process message
            can_decode_db2(ch, RxMsg.buf);
        }
        else {
            log_printf("*** CAN DB2 RX - Bad ID:%02X", RxMsg.id);
            DB2_fifo_Ovr_Cnt++;  // FIFO overrun count
        }

        // if fifo is empty, clear ready flag
        if(db2_rx_fifo.head == db2_rx_fifo.tail) {
            DB2_Rx_Rdy = 0;
        }
    }
#if 0  //
    // check for timeouts
    for(ch=0;ch<NUM_DIB_CH;ch++){
        if(DB2_ok[ch]){
            DB2_timer[ch]++;
            if(DB2_timer[ch] > CAN_DB2_RX_TMOUT){
                DB2_ok[ch] = 0;
                can_clear_db2(ch);

                if(can_verbose >= 1)
                    log_printf("DB2[%u] timeout", ch+1);
            }
        }
    }
#endif
    if(DB2_fifo_full){
        DB2_fifo_full = 0;
        DB2_fifo_Ovr_Cnt++;  // FIFO overrun count
        log_printf("*** DB2 fifo Overrun count:%u", DB2_fifo_Ovr_Cnt);
    }

    // Handle DB3 DIB Version Messages
    if(DB3_Rx_Rdy){
        // pop msg into local buf
        fifo_pop(&db3_rx_fifo, &RxMsg);

        // decode sending channel SIB 0..F
        ch = (RxMsg.id & 0xF0) >> 4;

        DB3_Rx_Cnt[ch]++;
        if(DB3_Rx_Cnt[ch] > 9999)
            DB3_Rx_Cnt[ch] = 0;


        if(can_verbose > 4) {
            log_printf("CAN DB3 RX [%3u] Ovr:%u ID:%03X BCnt:%u Dat:",
                DB3_Rx_Cnt[ch], DB3_Ovr_Cnt, RxMsg.id, RxMsg.len);
            for(i=0; i<RxMsg.len; i++){
                console_printf(" %02X", RxMsg.buf[i]);
            }
        }

#if 0
        DB3_timer[ch] = 0;
        if(!DB3_ok[ch]){
            DB3_ok[ch] = 1;
            if(can_verbose >= 1)
                log_printf("DB3[%u] OK", ch+1);
        }
#endif

        if((RxMsg.id & 0xF0F) == DB3_BASE_ID){
            // decode and process message
            can_decode_db3(ch, RxMsg.buf);
        }
        else {
            log_printf("*** CAN DB3 RX - Bad ID:%02X", RxMsg.id);
            DB3_fifo_Ovr_Cnt++;  // FIFO overrun count
        }

        // if fifo is empty, clear ready flag
        if(db3_rx_fifo.head == db3_rx_fifo.tail) {
            DB3_Rx_Rdy = 0;
        }
    }
#if 0
    // check for timeouts
    for(ch=0;ch<NUM_DIB_CH;ch++){
        if(DB3_ok[ch]){
            DB3_timer[ch]++;
            if(DB3_timer[ch] > CAN_DB3_RX_TMOUT){
                DB3_ok[ch] = 0;
                can_clear_db3(ch);

                if(can_verbose >= 1)
                    log_printf("DB3[%u] timeout", ch+1);
            }
        }
    }
#endif
    if(DB3_fifo_full){
        DB3_fifo_full = 0;
        DB3_fifo_Ovr_Cnt++;  // FIFO overrun count
        log_printf("*** DB3 fifo Overrun count:%u", DB3_fifo_Ovr_Cnt);
    }

    // Handle DIB4 messages
    if(DB4_Rx_Rdy){
        // pop msg into local buf
        fifo_pop(&db4_rx_fifo, &RxMsg);

        // decode sending channel SIB 0..F
        ch = (RxMsg.id & 0xF0) >> 4;

        DB4_Rx_Cnt[ch]++;
        if(DB4_Rx_Cnt[ch] > 9999)
            DB4_Rx_Cnt[ch] = 0;


//        if(can_verbose > 4) {
        if(can_verbose > 3) {
            log_printf("CAN DB4 RX [%3u] Ovr:%u ID:%03X BCnt:%u Dat:",
                DB4_Rx_Cnt[ch], DB4_Ovr_Cnt, RxMsg.id, RxMsg.len);
            for(i=0; i<RxMsg.len; i++){
                console_printf(" %02X", RxMsg.buf[i]);
            }
        }

#if 0
        DB4_timer[ch] = 0;
        if(!DB4_ok[ch]){
            DB4_ok[ch] = 1;
            if(can_verbose >= 1)
                log_printf("DB4[%u] OK", ch+1);
        }
#endif

        if((RxMsg.id & 0xF0F) == DB4_BASE_ID){
            // decode and process message
            can_decode_db4(ch, RxMsg.buf);
        }
        else {
            log_printf("*** CAN DB4 RX - Bad ID:%02X", RxMsg.id);
            DB4_fifo_Ovr_Cnt++;  // FIFO overrun count
        }

        // if fifo is empty, clear ready flag
        if(db4_rx_fifo.head == db4_rx_fifo.tail) {
            DB4_Rx_Rdy = 0;
        }
    }
#if 0
    // check for timeouts
    for(ch=0;ch<NUM_DIB_CH;ch++){
        if(DB4_ok[ch]){
            DB4_timer[ch]++;
            if(DB4_timer[ch] > CAN_DB4_RX_TMOUT){
                DB4_ok[ch] = 0;
                can_clear_db4(ch);

                if(can_verbose >= 1)
                    log_printf("DB4[%u] timeout", ch+1);
            }
        }
    }
#endif
    if(DB4_fifo_full){
        DB4_fifo_full = 0;
        DB4_fifo_Ovr_Cnt++;  // FIFO overrun count
        log_printf("*** DB4 fifo Overrun count:%u", DB4_fifo_Ovr_Cnt);
    }

    // Every 200mS - send NC1 status message
    tx_tmr++;
    if(tx_tmr > 20){
        if(rotsw == 0)
            can_send_nc1();
        tx_tmr = 0;
    }


    if(DS4_Rx_Rdy){   // Action Cmd Response from DS

        if(++DS4_Rx_Cnt > 9999)
            DS4_Rx_Cnt = 0;

        if(can_verbose > 4) {
            log_printf("CAN DS4 RX [%3u] Ovr:%u ID:%03X BCnt:%u Dat:",
                DS4_Rx_Cnt, DS4_Ovr_Cnt, DS4_MsgObj.ulMsgID, DS4_MsgObj.ulMsgLen);
            for(i=0; i<DS4_MsgObj.ulMsgLen; i++){
                console_printf(" %02X", DS4_Buf[i]);
            }
        }

        if(DS4_MsgObj.ulMsgID == DS4_ID){
            can_decode_ds4(DS4_Buf);    // Handle message
            Can_Act_Busy = 0;    /* Action Cmd no longer pending (OK for next) */
        }
        else {
            log_printf("*** CAN DS4 RX - Bad ID:%02X", DS4_MsgObj.ulMsgID);
        }

        DS4_Rx_Rdy = 0;
    }


    /*
    |  Check that any pending TX is completed within 10msec.
    |  - Otherwise abort and show message
    */
    if(Can_Tx_Busy){
        if(++Can_Tx_Tmr > 10){  /* more than 100msec */
            log_printf("CAN TX Busy Timeout");
            Can_Tx_Busy = 0;
            Can_Act_Busy = 0;
        }
    }

    if(Can_Act_Busy){
        if(++Can_Act_Tmr > 10){  /* more than 100msec */
            log_printf("*** CAN ACT Timeout, cmd:%02Xh", Can_Act_Cmd);
            Can_Act_Busy = 0;
        }
    }


    if(++can_busoff_timer >= 50){  /* every 500msec */
        can_busoff_timer = 0;
        /* Periodically check if CAN controller is in BUSOFF state.
         | Typically this occurs when there is nobody else on bus to talk to
         | or when a serious communication fault exists.  Our approach here
         | is to simply try again every 1/2 second.
         */
        can_stat = CANStatusGet(CAN0_BASE, CAN_STS_CONTROL);
        if(can_stat & CAN_STATUS_BUS_OFF){  /* BOff? */
            // Re-enable CAN controller (clear INIT bits)
            CANEnable(CAN0_BASE);

            if (!can_boff){
                log_printf("BOFF, SR:%02X", can_stat);
                can_boff = 1;
            }
            Can_Tx_Busy = 0;
        }
        else {
            if(can_boff){
                log_printf("BOFF cleared, SR:%02X", can_stat);
                can_boff = 0;
            }
        }
    }
}

//*****************************************************************************
//
// can_cmd() - CAN console command handler.
//
// can              : show CAN status
// can stat         : show CAN status
// can verb <1-5>    : set CAN verbose level 1-5
// can ?            : show CAN command help
//*****************************************************************************
int
can_cmd(int argc, char *argv[])
{
    long ltemp;

    if(argc > 1){   // one or more parameter
        if(!(strcasecmp(argv[1], "stat"))){
            can_show_stat();
        }
        else if(!(strcasecmp(argv[1], "resend")) ){
            // request resend of all data
            // (handled in elcs_update()
            can_send_flag = 1;
        }
        else if(!(strcasecmp(argv[1], "verb")) ){
            if(argc > 2 ){
                ltemp = strtol(argv[2], NULL, 0);
                if(ltemp >= 0 && ltemp <=5) {
                    can_verbose = ltemp;
                }
            }
            console_printf("can_verbose: %u\n", can_verbose);
        }
        else {  // show help
            console_printf("can             : show can status\n");
            console_printf("can resend      : request EC resend all CAN data\n");
            console_printf("can stat        : show can status\n");
            console_printf("can verb <1-5>  : set CAN verbose level 1-5\n");
            console_printf("can ?           : show help\n");
        }
    }
    else {  // no parameters - show can status
        can_show_stat();
    }


    //
    // Return success.
    //
    return(0);
}



/*
|----------------------------------------------------------------
|  CAN_SHOW_STAT() - show CAN task status values
|
|----------------------------------------------------------------
*/
void can_show_stat(void)
{
    console_printf("\n*** CAN Status ***");
    console_printf("\nObj: 1 TX ID:%03X Msk:%03X Cnt:%4u Len:%3u flags:%02X",
            Tx_MsgObj.ulMsgID,
            Tx_MsgObj.ulMsgIDMask,
            Can_Tx_Cnt,
            Tx_MsgObj.ulMsgLen,
            Tx_MsgObj.ulFlags
    );

    console_printf("\nObj: 2 RX ID:%03X Msk:%03X Cnt:%4u Ovr:%3u Len:%u flags:%02X",
            EC1_MsgObj.ulMsgID,
            EC1_MsgObj.ulMsgIDMask,
            EC1_Rx_Cnt,
            EC1_Ovr_Cnt,
            EC1_MsgObj.ulMsgLen,
            EC1_MsgObj.ulFlags
    );

    console_printf("\nObj: 3 RX ID:%03X Msk:%03X Cnt:%4u Ovr:%3u Len:%u flags:%02X",
            EC2_MsgObj.ulMsgID,
            EC2_MsgObj.ulMsgIDMask,
            EC2_Rx_Cnt,
            EC2_Ovr_Cnt,
            EC2_MsgObj.ulMsgLen,
            EC2_MsgObj.ulFlags
    );

    console_printf("\nObj: 4 RX ID:%03X Msk:%03X Cnt:%4u Ovr:%3u Len:%u flags:%02X",
            EC3_MsgObj.ulMsgID,
            EC3_MsgObj.ulMsgIDMask,
            EC3_Rx_Cnt,
            EC3_Ovr_Cnt,
            EC3_MsgObj.ulMsgLen,
            EC3_MsgObj.ulFlags
    );

    console_printf("\nObj: 5 RX ID:%03X Msk:%03X Cnt:%4u Ovr:%3u Len:%u flags:%02X",
            EC8_MsgObj.ulMsgID,
            EC8_MsgObj.ulMsgIDMask,
            EC8_Rx_Cnt,
            EC8_Ovr_Cnt,
            EC8_MsgObj.ulMsgLen,
            EC8_MsgObj.ulFlags
    );

    console_printf("\nObj: 6 RX ID:%03X Msk:%03X Cnt:%4u Ovr:%3u Len:%u flags:%02X",
            DB1_MsgObj.ulMsgID,
            DB1_MsgObj.ulMsgIDMask,
            DB1_Rx_Cnt[0],
            DB1_Ovr_Cnt,
            DB1_MsgObj.ulMsgLen,
            DB1_MsgObj.ulFlags
    );
    console_printf(" FO:%u", DB1_fifo_Ovr_Cnt);

    console_printf("\nObj: 7 RX ID:%03X Msk:%03X Cnt:%4u Ovr:%3u Len:%u flags:%02X",
            DB2_MsgObj.ulMsgID,
            DB2_MsgObj.ulMsgIDMask,
            DB2_Rx_Cnt[0],
            DB2_Ovr_Cnt,
            DB2_MsgObj.ulMsgLen,
            DB2_MsgObj.ulFlags
    );
    console_printf(" FO:%u", DB2_fifo_Ovr_Cnt);

    console_printf("\nObj: 8 RX ID:%03X Msk:%03X Cnt:%4u Ovr:%3u Len:%u flags:%02X",
            DB3_MsgObj.ulMsgID,
            DB3_MsgObj.ulMsgIDMask,
            DB3_Rx_Cnt[0],
            DB3_Ovr_Cnt,
            DB3_MsgObj.ulMsgLen,
            DB3_MsgObj.ulFlags
    );
    console_printf(" FO:%u", DB3_fifo_Ovr_Cnt);

    console_printf("\nObj: 9 RX ID:%03X Msk:%03X Cnt:%4u Ovr:%3u Len:%u flags:%02X",
            DB4_MsgObj.ulMsgID,
            DB4_MsgObj.ulMsgIDMask,
            DB4_Rx_Cnt[0],
            DB4_Ovr_Cnt,
            DB4_MsgObj.ulMsgLen,
            DB4_MsgObj.ulFlags
    );
    console_printf(" FO:%u", DB4_fifo_Ovr_Cnt);

    console_printf("\nObj:10 RX ID:%03X Msk:%03X Cnt:%4u Ovr:%3u Len:%u flags:%02X",
            DS4_MsgObj.ulMsgID,
            DS4_MsgObj.ulMsgIDMask,
            DS4_Rx_Cnt,
            DS4_Ovr_Cnt,
            DS4_MsgObj.ulMsgLen,
            DS4_MsgObj.ulFlags
    );


    console_printf("\n");
}



/*
|-----------------------------------------------------------
|  CAN_decode_ec1() - decode and process received EC1 msg
|
|  EC1 summary:
|    Byte 0:  ELCS Status Flags
|    Byte 1:  SYS_STATE
|    Byte 2:  SYS_FAULT
|    Byte 3:
|    Byte 4:
|    Byte 5:
|    Byte 6:
|    Byte 7:
|
|
|  EC1 packet format:
|    Byte 0:  SYS Status Flags
|         bit 0.0 [0x01] = RESET_FLAG, 1=EC recently reset
|         bit 0.1 [0x02] =
|         bit 0.2 [0x04] =
|         bit 0.3 [0x08] = BYPASS_MODE, 1=one or more locks are bypassed
|         bit 0.4 [0x10] = LOCAL_MODE, 1=Local Front Panel Control
|         bit 0.5 [0x20] = CFG_VALID, 1=Configuration is Valid
|         bit 0.6 [0x40] = SYS_LOCK, 1=System Lock Asserted
|         bit 0.7 [0x80] = SYS_ESTOP, 1=System E-Stop Asserted
|
|    Byte 1:  SYS_STATE
|
|    Byte 2:  SYS_FAULT
|
|    Byte 3:  LAMP_STAT
|         bit 3.0 [0x01] = CPUOK_LAMP.0
|         bit 3.1 [0x02] = CPUOK_LAMP.1
|         bit 3.2 [0x04] = CPUOK_LAMP.2
|                            0 = CPU OK Lamp OFF
|                            1 = CPU OK Org Lamp
|                            2 = CPU OK Blue Lamp
|                            3 = CPU OK Flashing Org Lamp
|                            4 = CPU OK Flashing Blu Lamp
|
|         bit 3.3 [0x08] = POWER_LAMP.0
|         bit 3.4 [0x10] = POWER_LAMP.1
|         bit 3.5 [0x20] = POWER_LAMP.2
|                            0 = POWER Lamp OFF
|                            1 = POWER Org Lamp
|                            2 = POWER Blue Lamp
|                            3 = POWER flashing org lamp
|                            4 = POWER Flashing blu Lamp
|
|         bit 3.6 [0x40] = STAT_LAMP.0
|         bit 3.7 [0x80] = STAT_LAMP.1
|                            0 = STAT Lamp OFF
|                            1 = STAT Org Lamp
|                            2 = STAT Blue Lamp
|                            3 = STAT flashing org lamp
|                            4 = STAT Flashing blu Lamp
|
|     Byte 4:  TDS States
|         bit 4.0 [0x01] = TDS_LOCK.0
|         bit 4.1 [0x02] = TDS_LOCK.1
|                            0 = LOCK not used (lamp off)
|                            1 = LOCK ON (lamp ORG)
|                            2 = LOCK OFF (lamp BLU)
|                            3 = LOCK BYPASSED (flash Blu)
|
|         bit 4.2 [0x04] = TDS_LINK.0
|         bit 4.3 [0x08] = TDS_LINK.1
|                            0 = No Connection (lamp off)
|                            1 = Device Init (ORG)
|                            2 = Device OK (BLU)
|                            3 = Device Fault (Flash Org)
|
|         bit 4.4 [0x10] = STAT_LAMP.2  (combine with 3.6, 3.7)
|
|         bit 4.5 [0x20] = SYS_READY.0
|         bit 4.6 [0x40] = SYS_READY.1
|         bit 4.7 [0x80] = SYS_READY.2
|                            0 = Not Ready for RUN
|                            1 = Ready for RUN state
|                            2 = Device Stop state (not ready)
|                            3 = All Ready except SW Lock
|                            4 = Remote Run Mode
|                            5 = Local Run Mode
|
|    Byte 5: spare
|    Byte 6: SYS_FAULT_VAL (LSB)
|    Byte 7: SYS_FAULT_VAL (MSB)
|-----------------------------------------------------------
*/
void can_decode_ec1(unsigned char msg_buf[])
{
    BYTE btemp;
    WORD wtemp;

    btemp = msg_buf[0];
    if(btemp != ec1_stat.sys_flags){
        ec1_stat.sys_flags = btemp;
        if(can_verbose > 2)
            log_printf("sys_flags: %02Xh", ec1_stat.sys_flags);
    }

    btemp = msg_buf[1];
    if(btemp != ec1_stat.sys_state){
        ec1_stat.sys_state = btemp;
        if(can_verbose > 2)
            log_printf("sys_state: %u-%s", ec1_stat.sys_state, sysst_nam[ec1_stat.sys_state]);
    }

    btemp = msg_buf[2];
    if(btemp != ec1_stat.sys_fault){
        ec1_stat.sys_fault = btemp;
        if(can_verbose > 2)
            log_printf("sys_fault: %u", ec1_stat.sys_fault);
    }

#if 0  // not used
    btemp = msg_buf[3] & 0x07;
    if(btemp != ec1_stat.cpuok_lamp){
        ec1_stat.cpuok_lamp = btemp;
        if(can_verbose > 2)
            log_printf("cpuok_lamp: %u", ec1_stat.cpuok_lamp);
    }

    btemp = (msg_buf[3] & 0x38)>>3;
    if(btemp != ec1_stat.pwr_lamp){
        ec1_stat.pwr_lamp = btemp;
        if(can_verbose > 2)
            log_printf("pwr_lamp: %u", ec1_stat.pwr_lamp);
    }

    btemp = (msg_buf[3] & 0xC0)>>6;
    if(msg_buf[4] & 0x10)
        btemp |= 0x04;
    if(btemp != ec1_stat.stat_lamp){
        ec1_stat.stat_lamp = btemp;
        if(can_verbose > 2)
            log_printf("stat_lamp: %u", ec1_stat.stat_lamp);
    }



    btemp = (msg_buf[4] & 0x0C)>>2;
    if(btemp != ec1_stat.tds_link){
        ec1_stat.tds_link = btemp;
        if(can_verbose > 2)
            log_printf("tds_link: %u", ec1_stat.tds_link);
    }
#endif

    btemp = msg_buf[4] & 0x03;
    if(btemp != ec1_stat.tds_lock){
        ec1_stat.tds_lock = btemp;
        if(can_verbose > 2)
            log_printf("tds_lock: %u", ec1_stat.tds_lock);
    }

    btemp = (msg_buf[4] & 0xE0)>>5;
    if(btemp != ec1_stat.sys_ready){
        ec1_stat.sys_ready = btemp;
        if(can_verbose > 2)
            log_printf("sys_ready: %u", ec1_stat.sys_ready);
    }

    wtemp = (WORD)msg_buf[6] + ((WORD)(msg_buf[7])<<8);
    if(wtemp != ec1_stat.fault_val){
        ec1_stat.fault_val = wtemp;
        if(can_verbose > 2)
            log_printf("sys_fault_val: %u", ec1_stat.fault_val);
    }

    // clear waiting for EC1 flag
    wait_ec1_flag = 0;
}

/*
|-----------------------------------------------------------
|   CAN_SHW_EC1_STATUS() - display EC1 status values
|-----------------------------------------------------------
*/
void can_shw_ec1_status(void)
{
    console_printf("\nsys_flags:%02Xh  sys_state:%u-%s  sys_fault:%u",
        ec1_stat.sys_flags, ec1_stat.sys_state, sysst_nam[ec1_stat.sys_state], ec1_stat.sys_fault);
#if 0
    console_printf("\ncpuok_lamp: %u  pwr_lamp: %u  stat_lamp: %u",
        ec1_stat.cpuok_lamp, ec1_stat.pwr_lamp, ec1_stat.stat_lamp);
    console_printf("\ntds_lock: %u  tds_link: %u",
        ec1_stat.tds_lock, ec1_stat.tds_link);
#endif
    console_printf("\ntds_lock: %u  sys_ready:%u  fault_val:%u",
        ec1_stat.tds_lock, ec1_stat.sys_ready, ec1_stat.fault_val);
}


/*
|-----------------------------------------------------------
|   CAN_CLEAR_EC1()  -  clear EC1 status data
|-----------------------------------------------------------
*/
void can_clear_ec1(void)
{
    ec1_stat.sys_flags = 0;
    ec1_stat.sys_state = 0;
    ec1_stat.sys_fault = 0;
#if 0
    ec1_stat.cpuok_lamp = 0;
    ec1_stat.pwr_lamp = 0;
    ec1_stat.stat_lamp = 0;
    ec1_stat.tds_link = 0;
#endif
    ec1_stat.tds_lock = 0;
    ec1_stat.sys_ready = 0;
    ec1_stat.fault_val = 0;
    wait_ec1_flag = 0;

}

/*
|---------------------------------------------------------------
|  CAN_DECODE_EC2()  -  decode EC2 Version pkt
|
|  This routine will decode and process the EC2 Version pkt
|
|  EC2 summary:
|    Byte 0:  Minor Rev
|    Byte 1:  Major Rev
|    Byte 2:  YMD, LSB
|    Byte 3:  YMD, MSB
|    Byte 4:  SERNO, LSB
|    Byte 5:  SERNO, MSB
|    Byte 6:  Resv
|    Byte 7:  Resv
|
|  EC2 packet format:
|    Byte 0:  Minor Rev Code: 8-Bit Integer YY:0-99
|             where version of format: X.YY
|    Byte 1:  Major Rev Code
|             bits 1.3-1.0:  Major Revision Code: X=0-9
|             bits 1.7-1.4:  Reserved
|
|    Byte 2:  YMD, LSB
|    Byte 3:  YMD, MSB
|             bits 2.4-2.0:  Day of Month: 1-31
|             bits 3.0-2.5:  Month: 1-12
|             bits 3.7-3.1:  Year of Century: 0-127
|                            Base Year 2000
|
|    Byte 4:  Device Serial Number, LSB
|    Byte 5:  Device Serial Number, MSB
|              16-bit integer 0-65535
|    Byte 6:  Reserved
|    Byte 7:  Reserved
|---------------------------------------------------------------
*/
void can_decode_ec2(unsigned char msg_buf[])
{
    unsigned char val;
    unsigned short newvers;
    unsigned short sval;

    newvers = 0;
    val = msg_buf[0];
    if(val != ec_vers.minor){
        ec_vers.minor = val;
        newvers = 1;
    }

    val = msg_buf[1] & 0x0F;
    if(val != ec_vers.major){
        ec_vers.major = val;
        newvers = 1;
    }

    val = msg_buf[2] & 0x1F;
    if(val != ec_vers.day){
        ec_vers.day = val;
        newvers = 1;
    }

    val = (msg_buf[2] & 0xE0) >> 5;
    val |= (msg_buf[3] & 0x01) << 3;
    if(val != ec_vers.month){
        ec_vers.month = val;
        newvers = 1;
    }

    val = (msg_buf[3] & 0xFE) >> 1;
    if(val != ec_vers.year){
        ec_vers.year = val;
        newvers = 1;
    }

    sval = (msg_buf[5] << 8) | msg_buf[4];
    if(sval != ec_vers.serno){
        ec_vers.serno = sval;
        newvers = 1;
    }

    if(newvers && (can_verbose > 2)) {
        log_newline();
        shw_ec_ver();
    }
}

/*
|---------------------------------------------------------------
|   CAN_EC2_CLEAR() - clear EC2 data values
|---------------------------------------------------------------
*/
void can_clear_ec2(void)
{
    ec_vers.major = 0;
    ec_vers.minor = 0;
    ec_vers.month = 0;
    ec_vers.day = 0;
    ec_vers.year = 0;
    ec_vers.serno = 0;
}



/*
|---------------------------------------------------------------
|  CAN_DECODE_DB1()  -  Decode and process DB1 DIB status pkt
|
|  This routine will decode and process the DB1 DIB status
|  packet for the selected channel
|
|  DB1 summary:
|    byte 0:   EStop Status - Estop status
|    byte 1:   Lock Status - Lock Status
|    byte 2:   DIO_STAT - DIO Status
|    byte 3:   COM_STAT - COMM Status
|    byte 4:   STATE + AUX Select - Device State and AUX select
|    byte 5:   FLAGS  - Misc condition flags
|    byte 6:   DIB Fault
|    byte 7:   AUX value (alternates)
|
|  DB1 packet format:
|
|     Byte 0:  ESTOP Status
|         bit 0.0 [0x01] = LOOP_ES, state of ES continuity loop
|                   0 = Loop Open (not connected)
|                   1 = Loop closed (device connected)
|
|         bit 0.1 [0x02] = DEV_ES, state of ES at device
|                   0 = Run (relay on)
|                   1 = Stop (relay off)
|
|         bit 0.2 [0x04] = LOC_ES, state of Local ES input from device
|                   0 = Run (+24V present)
|                   1 = Stop
|
|         bit 0.3 [0x08] = SYS_ES, state of ES output to device
|                   0 = Run (+24V present)
|                   1 = Stop
|
|         bit 0.4 [0x10] = BYPASS_ES, state of internal ES Bypass
|                   0 = Open (normal, not bypassed)
|                   1 = Closed (bypassed)
|
|         bit 0.5 [0x20] = spare
|         bit 0.6 [0x40] = spare
|         bit 0.7 [0x80] = spare
|
|     Byte 1:  ESL Status
|         bit 1.0 [0x01] = LOOP_LOCK, state of Lock continuity loop,
|                   0=Loop Open (not connected)
|                   1=Loop Closed (device connected)
|
|         bit 1.1 [0x02] = DEV_LOCK, state of System Lock at device
|                   0=UnLock
|                   1=Lock
|
|         bit 1.2 [0x04] = LOC_LOCK, state of Local Lock from device
|                   0=UnLock
|                   1=Lock
|
|         bit 1.3 [0x08] = SYS_LOCK, state of System Lock going to device
|                   0=UnLock
|                   1=Lock
|
|         bit 1.4 [0x10] = Lock Enable, state of Lock Enable (current mode)
|                   0 = Disabled, lock is currently disabled
|                   1 = Enabled, Lock is currently enabled
|
|         bit 1.5 [0x20] = Remote Lock Enable, state of Remote Lock Enable
|                   0 = Disabled, in remote mode
|                   1 = Enabled, in remote mode
|
|         bit 1.6 [0x40] = spare
|         bit 1.7 [0x80] = spare
|
|     Byte 2:  DIO_STAT
|         bit 2.0 [0x01] = DIn 1, 0=Off (high), 1=On (low)
|
|         bit 2.1 [0x02] = DIn 2, 0=Off (high), 1=On (low)
|
|         bit 2.2 [0x04] = DIn 3, 0=Off (high), 1=On (low)
|
|         bit 2.3 [0x08] = DIn 4, 0=Off (high), 1=On (low)
|
|         bit 2.4 [0x10] = DOut 1, 0=Off (high), 1=On (low)
|
|         bit 2.5 [0x20] = DOut 2, 0=Off (high), 1=On (low)
|
|         bit 2.6 [0x40] = DOut 3, 0=Off (high), 1=On (low)
|
|         bit 2.7 [0x80] = DOut 4, 0=Off (high), 1=On (low)
|
|     Byte 3:  COM_STAT
|         bit 3.0 [0x01] = COMM_OK, 1=Comm connection is active
|
|         bit 3.1 [0x02] = COMM_ID, 1=Device ID Data has been sent
|
|         bit 3.2 [0x04] = COMM_CFG, 1=DIB CFG data has been sent
|
|         bit 3.3 [0x08] = reserved
|
|         bit 3.4 [0x10] = reserved
|
|         bit 3.5 [0x20] = reserved
|
|         bit 3.6 [0x40] = COMM_RST_EVT, 1=Reset Occurrred
|
|         bit 3.7 [0x80] = COMM_TMOUT_EVT, 1=Comm Timeout Event Occurred
|
|
|     Byte 4:  Device State + Fault Code
|         bits 4.0-4.3:  DIB State:
|                          DEV_NODEVICE_ST   0   // No Device
|                          DEV_FAULT_ST      1   // Fault state
|                          DEV_SVC_ST        2   // Service State
|                          DEV_INIT_ST       3   // Initializing
|                          DEV_NOTUSED_ST    4   // Device Not Used
|                          DEV_STANDBY_ST    5   // Standby
|                          DEV_NO_LOC_ST     6   // No Local ESTOP or LOCK State
|                          DEV_LOC_ESTOP_ST  7   // Local E-Stop Set
|                          DEV_ESTOP_CLR_ST  8   // Local E-Stop Clear (no Lock)
|                          DEV_LOCK_DIS_ST   9   // Lock Disabled
|                          DEV_LOC_LOCK_ST  10   // Local Lock Set
|                          DEV_UNLOCK_ST    11   // Local Lock Clear
|
|         bits 4.4-4.7:  Aux Value selector
|                       Specifies what value is contained in BYTE 7
|                           0 = Reserved Byte 1 (V24MON)
|                           1 = Reserved Byte 2 (VAMM)
|                           2 = Reserved Byte 3 (spare)
|                           others tbd
|
|     Byte 5:  Local States
|         bit 5.0 [0x01] = LOC_ESTOP.0
|         bit 5.1 [0x02] = LOC_ESTOP.1
|                            0 = None (lamp off)
|                            1 = ESTOP ON (lamp RED)
|                            2 = ESTOP OFF (lamp GRN)
|                            3 = rsvd
|
|         bit 5.2 [0x04] = LOC_LOCK.0
|         bit 5.3 [0x08] = LOC_LOCK.1
|                            0 = None (lamp off)
|                            1 = LOCK ON (lamp ORG)
|                            2 = LOCK OFF (lamp BLU)
|                            3 = LOCK BYPASSED (flash Blu)
|
|         bit 5.4 [0x10] = LINK.0
|         bit 5.5 [0x20] = LINK.1
|                            0 = No device (lamp off)
|                            1 = Device Init (ORG)
|                            2 = Device OK (BLU
|                            3 = Device Fault (Flash Org)
|
|         bit 5.6 [0x40] = CFG_VALID
|                            0 = Configuration is Invalid (doesn't agree with ELCC CFG)
|                            1 = Configuration is Valid (OK to run)
|
|         bit 5.7 [0x80] = DIB_READY
|                            0 = DIB ch is not ready for system operation
|                                (fault, Estop or Lock active)
|                            1 = DIB Ch is ready for system operation
|                                (no fault, Estop or Lock is active)
|
|
|     Byte 6:  DIB Fault
|                DEV_FLT_NONE           0     // No device fault
|                DEV_FLT_STATE          1     // Bad State Error
|                DEV_FLT_INTLK          2     // Interlock HW fault
|                DEV_FLT_NOCOMM         3     // Comm Fault
|                DEV_FLT_BADID          4     // Bad ID fault
|                DEV_FLT_ESCAP          5     // Bad ES Cap fault
|                DEV_FLT_LKCAP          6     // Bad Lock Cap fault
|                DEV_FLT_ESBYP          7     // Invalid ESTOP Bypass
|                DEV_FLT_NODEV          8     // Device Not Preset
|                DEV_FLT_CFG_CRC_ERR    9     // Config CRC Fault
|                DEV_FLT_CFG_DEF_ERR    10    // Config Defaults Loaded
|                DEV_FLT_BADCRC_ERR     11    // Comm CRC error
|                DEV_FLT_BADCMD_ERR     12    // Comm Bad Command error
|                DEV_FLT_BADLEN_ERR     13    // Comm Bad Length error
|                DEV_FLT_FIFO_ERR       14    // Comm FIFO overrun error
|                DEV_FLT_TMOUT_ERR      15    // Comm Timeout error
|                DEV_FLT_NRDY_ERR       16    // Not Ready in RUN error
|                DEV_FLT_ESCAB_ERR      17    // EStop Cable Unplugged
|                DEV_FLT_LKCAB_ERR      18    // Lock Cable Unplugged
|                DEV_FLT_ESSTAT_ERR     19    // Sys EStop Status Error
|                DEV_FLT_LKSTAT_ERR     20    // Sys Lock Status Error
|                DEV_FLT_CANOVR_ERR     21    // CAN RX overrun error  (SIM ONLY)
|                DIB_V1LOW_ERR          22    // Voltage #1 Low error (V24)
|                DIB_V2LOW_ERR          23    // Voltage #2 Low error (VAMM)
|                DEV_FLT_UNKNOWN        22    // Unknown Fault
|
|     Byte 7:  AUX Value
|              Value can be one of several, as indicated by 4.4-4.7
|              0=Reserved Value 1 (from DIB)
|              1=Reserved Value 2 (from DIB)
|              2=Reserved Value 3 (from DIB)
|
|
|---------------------------------------------------------------
*/
void can_decode_db1(unsigned ch, unsigned char msg_buf[])
{
    BYTE btemp;
    BYTE select;
    int change;

    change = 0;  // look for changes


    btemp = msg_buf[0];
    if(btemp != dib_stat[ch].es_stat){
        dib_stat[ch].es_stat = btemp;
        if(can_verbose >= 2) {
            log_newline();
            dib_shw_ch(ch);
            dib_shw_es(ch);
        }
        change = 1;
    }

    btemp = msg_buf[1];
    if(btemp != dib_stat[ch].lk_stat){
        dib_stat[ch].lk_stat = btemp;
        if(can_verbose >= 2) {
            log_newline();
            dib_shw_ch(ch);
            dib_shw_lk(ch);
        }
        change = 1;
    }


    btemp = msg_buf[2];
    if(btemp != dib_stat[ch].dio_stat){
        dib_stat[ch].dio_stat = btemp;
        if(can_verbose >= 2){
            log_newline();
            dib_shw_ch(ch);
            dib_shw_dio(ch);
        }
        change = 1;
    }

    btemp = msg_buf[3];
    if(btemp != dib_stat[ch].comm_stat){
        dib_stat[ch].comm_stat = btemp;
        if(can_verbose >= 2){
            log_newline();
            dib_shw_ch(ch);
            dib_shw_comm(ch);
        }
        change = 1;
    }

    btemp = msg_buf[4] & 0x0F;
    if(btemp != dib_stat[ch].devst){
        dib_stat[ch].devst = btemp;
        if(can_verbose >= 2) {
            log_newline();
            dib_shw_ch(ch);
            dib_shw_devst(ch);
        }
        change = 1;
    }

    btemp = msg_buf[5] & 0x03;
    if(btemp != dib_stat[ch].loc_estop){
        dib_stat[ch].loc_estop = btemp;
        if(can_verbose >= 2) {
            log_newline();
            dib_shw_ch(ch);
            dib_shw_les(ch);
        }
        change = 1;
    }

    btemp = (msg_buf[5] & 0x0C)>>2;
    if(btemp != dib_stat[ch].loc_lock){
        dib_stat[ch].loc_lock = btemp;
        if(can_verbose >= 2){
            log_newline();
            dib_shw_ch(ch);
            dib_shw_llk(ch);
        }
        change = 1;
    }

    btemp = (msg_buf[5] & 0x30)>>4;
    if(btemp != dib_stat[ch].link){
        dib_stat[ch].link = btemp;
        if(can_verbose >= 2){
            log_newline();
            dib_shw_ch(ch);
            dib_shw_link(ch);
        }
        change = 1;
    }

    btemp = 0;
    if(msg_buf[5] & 0x80)
        btemp = 1;
    if(btemp != dib_stat[ch].ready){
        dib_stat[ch].ready = btemp;
        if(can_verbose >= 2){
            log_newline();
            dib_shw_ch(ch);
            dib_shw_ready(ch);
        }
        change = 1;
    }

    btemp = 0;
    if(msg_buf[5] & 0x40)
        btemp = 1;
    if(btemp != dib_stat[ch].cfg_valid){
        dib_stat[ch].cfg_valid = btemp;
        if(can_verbose >= 2){
            log_newline();
            dib_shw_ch(ch);
            dib_shw_cfg_valid(ch);
        }
        change = 1;
    }


    btemp = msg_buf[6];
    if(btemp != dib_stat[ch].fault){
        dib_stat[ch].fault = btemp;
        if(can_verbose >= 2) {
            log_newline();
            dib_shw_ch(ch);
            dib_shw_fault(ch);
        }
        change = 1;
    }

    // Store alternating AUX bytes
    btemp = msg_buf[7];
    select = (msg_buf[4] & 0xF0) >> 4;
    if(select == 0){
        if(dib_stat[ch].aux1 != btemp){
            dib_stat[ch].aux1 = btemp;
//          change =  1;    // V0.06 - no change flag
        }
    }
    else if(select == 1){
        if(dib_stat[ch].aux2 != btemp){
            dib_stat[ch].aux2 = btemp;
//          change =  1;    // V0.06 - no change flag
        }
    }
    else if(select == 2){
        if(dib_stat[ch].aux3 != btemp){
            dib_stat[ch].aux3 = btemp;
//          change =  1;    // V0.06 - no change flag
        }
    }
    // else unknown selector?


    // flag if anything changed
    if(change)
        dib_stat[ch].change_flags |= DIB_CHG_STAT; // port status has changed

}


/*
|---------------------------------------------------------------
|   CAN_CLEAR_DB1() - clear DB1 data values
|---------------------------------------------------------------
*/
void can_clear_db1(unsigned ch)
{
    dib_stat[ch].es_stat = 0;
    dib_stat[ch].lk_stat = 0;
    dib_stat[ch].dio_stat = 0;
    dib_stat[ch].comm_stat = 0;
    dib_stat[ch].devst = 0;
    dib_stat[ch].fault = 0;
    dib_stat[ch].loc_estop = 0;
    dib_stat[ch].loc_lock = 0;
    dib_stat[ch].link = 0;
    dib_stat[ch].ready = 0;
    dib_stat[ch].cfg_valid = 0;
    dib_stat[ch].change_flags |= DIB_CHG_STAT;   // port status has changed
}


/*
|---------------------------------------------------------------
|   CAN_FLUSH_DB1_FIFO() - flush all DB1 RX FIFO's
|---------------------------------------------------------------
*/
void can_flush_db1_fifo(void)
{
	unsigned ch;

    IntDisable(INT_CAN0);

    fifo_flush(&db1_rx_fifo);
    DB1_Rx_Rdy = 0;

    fifo_flush(&db18_rx_fifo);
    DB18_Rx_Rdy = 0;

    for(ch=0; ch<16; ch++)
    	DB1_timer[ch] = 0;

    IntEnable(INT_CAN0);


}


/*
|---------------------------------------------------------------
|  CAN_DECODE_DB2()  -  Decode and process DB2 message
|
|  This routine will decode and process the DB2
|  DIB device capabilities packet.
|
|  DB2 summary:
|    byte 0:  ID, LSB
|    byte 1:  ID, MSB  - Device ID
|    Byte 2:  ESTOP_CAP - Estop capabilities
|    Byte 3:  LOCK_CAP - Lock capabilities
|    Byte 4:  RSV_CAP_1 - reserved capabilities #1
|    Byte 5:  RSV_CAP_2 - reserved capabilities #2
|    Byte 6:  RSV_CAP_3 - reserved capabilities #3
|    Byte 7:  RSV_CAP_4 - reserved capabilities #4
|
|  DB2 packet format:
|    Byte 0:  ID, LSB
|    Byte 1:  ID, MSB, 16-bit Device ID
|
|    Byte 2:  ESTOP_CAP - Estop capabilities
|         bit 2.0 [0x01] = Reserved
|         bit 2.1 [0x02] = Device requires reset to clear Local E-stop
|         bit 2.2 [0x04] = Device provides System E-Stop status
|         bit 2.3 [0x08] = Device requires System E-Stop
|         bit 2.4 [0x10] = Device generates Local ES #4
|         bit 2.5 [0x20] = Device generates Local ES #3
|         bit 2.6 [0x40] = Device generates Local ES #2
|         bit 2.7 [0x80] = Device generates Local ES #1
|
|
|    Byte 3:  LOCK_CAP - Lock Capabilites
|         bit 3.0 [0x01] = Reserved
|         bit 3.1 [0x02] = Reserved
|         bit 3.2 [0x04] = Reserved
|         bit 3.3 [0x08] = Reserved
|         bit 3.4 [0x10] = Device requires reset to clear Local Lock
|         bit 3.5 [0x20] = Device provides System Lock status
|         bit 3.6 [0x40] = Device requires System Lock
|         bit 3.7 [0x80] = Device can generate Local Lock
|
|    Byte 4:  RSV_CAP_1 - reserved capabilities #1
|    Byte 5:  RSV_CAP_2 - reserved capabilities #2
|    Byte 6:  RSV_CAP_3 - reserved capabilities #3
|    Byte 7:  RSV_CAP_4 - reserved capabilities #4
|---------------------------------------------------------------
*/
void can_decode_db2(unsigned ch, unsigned char msg_buf[])
{
    BYTE btemp;
    WORD wtemp;
    int change;

    change = 0;
    wtemp = msg_buf[0] + ((WORD)msg_buf[1]<<8);
    if(wtemp != dib_cfg[ch].id){
        dib_cfg[ch].id = wtemp;
        if(can_verbose > 2){
            log_newline();
            dib_shw_ch(ch);
            dib_shw_id(ch);
        }
        change = 1;
    }

    btemp = msg_buf[2];
    if(btemp != dib_cfg[ch].estop_cap){
        dib_cfg[ch].estop_cap = btemp;
        if(can_verbose > 2){
            log_newline();
            dib_shw_ch(ch);
            dib_shw_escap(ch);
        }
        change = 1;
    }

    btemp = msg_buf[3];
    if(btemp != dib_cfg[ch].lock_cap){
        dib_cfg[ch].lock_cap = btemp;
        if(can_verbose > 2) {
            log_newline();
            dib_shw_ch(ch);
            dib_shw_lkcap(ch);
        }
        change = 1;
    }

    btemp = msg_buf[4];
    if(btemp != dib_cfg[ch].resv_1){
        dib_cfg[ch].resv_1 = btemp;
        if(can_verbose > 2){
            log_newline();
            dib_shw_ch(ch);
            dib_shw_rcap1(ch);
        }
        change = 1;
    }

    btemp = msg_buf[5];
    if(btemp != dib_cfg[ch].resv_2){
        dib_cfg[ch].resv_2 = btemp;
        if(can_verbose > 2){
            log_newline();
            dib_shw_ch(ch);
            dib_shw_rcap2(ch);
        }
        change = 1;
    }

    btemp = msg_buf[6];
    if(btemp != dib_cfg[ch].resv_3){
        dib_cfg[ch].resv_3 = btemp;
        if(can_verbose > 2){
            log_newline();
            dib_shw_ch(ch);
            dib_shw_rcap3(ch);
        }
        change = 1;
    }

    btemp = msg_buf[7];
    if(btemp != dib_cfg[ch].resv_4){
        dib_cfg[ch].resv_4 = btemp;
        if(can_verbose > 2){
            log_newline();
            dib_shw_ch(ch);
            dib_shw_rcap4(ch);
        }
        change = 1;
    }

    // flag if anything changed
    if(change)
        dib_stat[ch].change_flags |= DIB_CHG_PROP;  // device properties have changed
}

/*
|---------------------------------------------------------------
|   CAN_CLEAR_DB2() - clear DB2 data values
|---------------------------------------------------------------
*/
void can_clear_db2(unsigned ch)
{
    dib_cfg[ch].id = 0;
    dib_cfg[ch].estop_cap = 0;
    dib_cfg[ch].lock_cap = 0;
    dib_cfg[ch].resv_1 = 0;
    dib_cfg[ch].resv_2 = 0;
    dib_cfg[ch].resv_3 = 0;
    dib_cfg[ch].resv_4 = 0;
    dib_stat[ch].change_flags |= DIB_CHG_PROP;  // device properties have changed
}

/*
|---------------------------------------------------------------
|  CAN_DECODE_DB3()  -  decode DB3 DIB Version pkt
|
|  This routine will decode and process the DB3 Version pkt
|
|  DB3 summary:
|    Byte 0:  Minor Rev
|    Byte 1:  Major Rev
|    Byte 2:  YMD, LSB
|    Byte 3:  YMD, MSB
|    Byte 4:  SERNO, LSB
|    Byte 5:  SERNO, MSB
|    Byte 6:  HWCFG
|    Byte 7:  Resv
|
|  DB3 packet format:
|    Byte 0:  Minor Rev Code: 8-Bit Integer YY:0-99
|             where version of format: X.YY
|    Byte 1:  Major Rev Code
|             bits 1.3-1.0:  Major Revision Code: X=0-9
|             bits 1.7-1.4:  Reserved
|
|    Byte 2:  YMD, LSB
|    Byte 3:  YMD, MSB
|             bits 2.4-2.0:  Day of Month: 1-31
|             bits 3.0-2.5:  Month: 1-12
|             bits 3.7-3.1:  Year of Century: 0-127
|                            Base Year 2000
|
|    Byte 4:  Device Serial Number, LSB
|    Byte 5:  Device Serial Number, MSB
|              16-bit integer 0-65535
|    Byte 6:  Protocol Version + (HWCFG << 4)
|              HWCFG:
|                1=DIB (normal DIB)
|                2=SIB (Simulator)
|                3=ESM (Table Module)
|                4=AMM (Linac)
|    Byte 7:  Spare
|---------------------------------------------------------------
*/
void can_decode_db3(unsigned ch, unsigned char msg_buf[])
{
    unsigned char val;
    unsigned short newvers;
    unsigned short sval;

    newvers = 0;
    val = msg_buf[0];
    if(val != dib_vers[ch].minor){
        dib_vers[ch].minor = val;
        newvers = 1;
    }

    val = msg_buf[1] & 0x0F;
    if(val != dib_vers[ch].major){
        dib_vers[ch].major = val;
        newvers = 1;
    }

    val = msg_buf[2] & 0x1F;
    if(val != dib_vers[ch].day){
        dib_vers[ch].day = val;
        newvers = 1;
    }

    val = (msg_buf[2] & 0xE0) >> 5;
    val |= (msg_buf[3] & 0x01) << 3;
    if(val != dib_vers[ch].month){
        dib_vers[ch].month = val;
        newvers = 1;
    }

    val = (msg_buf[3] & 0xFE) >> 1;
    if(val != dib_vers[ch].year){
        dib_vers[ch].year = val;
        newvers = 1;
    }

    sval = (msg_buf[5] << 8) | msg_buf[4];
    if(sval != dib_vers[ch].serno){
        dib_vers[ch].serno = sval;
        newvers = 1;
    }

    val = msg_buf[6];
    if(val != dib_vers[ch].hwcfg){
        dib_vers[ch].hwcfg = val;
        newvers = 1;
    }

    if(newvers ) {
        if(can_verbose > 2){
            log_newline();
            dib_shw_ver(ch);
        }
        dib_stat[ch].change_flags |= DIB_CHG_PROP;  // device properties have changed
    }
}

/*
|---------------------------------------------------------------
|   CAN_CLEAR_DB3() - clear DB3 data values
|---------------------------------------------------------------
*/
void can_clear_db3(unsigned ch)
{
    dib_vers[ch].major = 0;
    dib_vers[ch].minor = 0;
    dib_vers[ch].month = 0;
    dib_vers[ch].day = 0;
    dib_vers[ch].year = 0;
    dib_vers[ch].serno = 0;
    dib_vers[ch].hwcfg = 0;
    dib_stat[ch].change_flags |= DIB_CHG_PROP;  // device properties have changed
}



/*
|---------------------------------------------------------------
|  CAN_DECODE_DB4()  -  Decode and Process DB4 Message
|
|  This routine will decode and process the DB4 DIB Name
|  packet for the selected channel.   This packet
|  contains up to 7 characters of the maximum 20 character
|  ASCII name.
|
|  Up to 3 packets are required to send all 20 ASCII chars.
|
|  DB4 packet format:
|    Byte 0:  Index
|    Byte 1:  NameStr[Index+0]
|    Byte 2:  NameStr[Index+1]
|    Byte 3:  NameStr[Index+2]
|    Byte 4:  NameStr[Index+3]
|    Byte 5:  NameStr[Index+4]
|    Byte 6:  NameStr[Index+5]
|    Byte 7:  NameStr[Index+6]
|
|---------------------------------------------------------------
*/
void can_decode_db4(unsigned ch, unsigned char msgbuf[])
{
    unsigned ndx;
    unsigned i;

#if 0
    if(can_verbose > 3){
        log_printf("db4[%u]:", ch);
        for(i=0;i<8;i++)
            console_printf("%02X,", msgbuf[i]);
    }
#endif

    ndx = msgbuf[0];
    for(i=1; i<=7; i++) {
        if(ndx >= 20) {  // force end of string when full
            msgbuf[i] = 0;
            ndx = 20;
        }
        if(dib_cfg[ch].name[ndx] != (char)msgbuf[i]){
            dib_cfg[ch].name[ndx] = (char)msgbuf[i];
            dib_cfg[ch].name_new = 1;
        }
        if(msgbuf[i] == 0) {
            // Message is complete
            if(dib_cfg[ch].name_new){
                if(can_verbose > 2){
                    log_newline();
                    dib_shw_name(ch);
                }
                dib_cfg[ch].name_new = 0;
                dib_stat[ch].change_flags |= DIB_CHG_PROP;  // device properties have changed
            }
            break;
        }
        ndx++;
    }
    if(ndx >= 20)
        ndx = 20;
    dib_cfg[ch].name[ndx] = '\0';  // ensure EOS

}

/*
|---------------------------------------------------------------
|   CAN_CLEAR_DB4() - clear DB4 data values
|---------------------------------------------------------------
*/
void can_clear_db4(unsigned ch)
{
    dib_cfg[ch].name[0] = '\0';
    dib_cfg[ch].name_new = 0;
    dib_stat[ch].change_flags |= DIB_CHG_CFG;
}

/*
|---------------------------------------------------------------
|   CAN_SEND_NC8_ACT() - send NC8 Action Message
|
|  This routine will format and send Event messages to EC
|  using NC8 CAN packets.   These messages sent to execute
|  infrequent tasks.    Each command packet received should
|  result in a EC08 response packet being received.
|
|
|  The format of a command packet is:
|    byte 0:   Command Value
|    byte 1:   Subcommand value
|    byte 2:   Value #1, LSB
|    byte 3:   Value #1, MSB
|    byte 4:   Value #2, LSB
|    byte 5:   Value #2, MSB
|    byte 6:   Value #3, LSB
|    byte 7:   Value #3, MSB
|
|  Command Types:
|    00    No Operation - echo back data values
|    01    Reset - Execute software reset
|    02    Get Software Version
|    03    Set Config Parameter
|    04    Get Config Parameter
|
|    20    Set SW Interlock
|    21    Set Setup/Run Mod
|    22    Clear Faults
|    23    Set Digital Output
|    24    Pulse Digital Output
|    25    Set Lock Enables
|    26    Set Port Config
|    27    Get Port Config
|    28    Save Port Config to NV
|    29    Clr EC RESET flag
|    2A    Resend all CAN data
|
|  Subcommand and data values vary according to the command type.
|
|  Command 01 - NOP
|  ---------------------------
|  Command Pkt:
|    byte 0:   00
|    byte 1:   data 1
|    byte 2:   data 2
|    byte 3:   data 3
|    byte 4:   data 4
|    byte 5:   data 5
|    byte 6:   data 6
|    byte 7:   data 7
|
|  Response:
|    byte 0:   00
|    byte 1:   data 1 (echo)
|    byte 2:   data 2 (echo)
|    byte 3:   data 3 (echo)
|    byte 4:   data 4 (echo)
|    byte 5:   data 5 (echo)
|    byte 6:   data 6 (echo)
|    byte 7:   data 7 (echo)
|
|  Command 01 - Reset
|  ---------------------------
|  Command Pkt:
|    byte 0:   01
|    byte 1:   0
|    byte 2:   AA    must be AA
|    byte 3:   55    must be 55
|    byte 4:   00
|    byte 5:   00
|    byte 6:   00
|    byte 7:   00
|
|  Response:
|    byte 0:   01
|    byte 1:   00
|    byte 2:   AA
|    byte 3:   55
|    byte 4:   00
|    byte 5:   00
|    byte 6:   00
|    byte 7:   00
|  Response packet is sent prior to reset execution.
|
|  Command 02 - Get Software Version
|  ---------------------------------
|  Command Pkt:
|    byte 0:   02
|    byte 1:   Device:
|               00 = ELCC Main Application
|               01 = ELCC Bootloader
|               02 = Network Application  (not supported here)
|               03 = Network Bootloader  (not supported here)
|               04 = Front Panel Application (not supported here)
|               05 = Front Panel Bootloader (not supported here)
|    byte 2:   00
|    byte 3:   00
|    byte 4:   00
|    byte 5:   00
|    byte 6:   00
|    byte 7:   00
|
|  Response:
|    byte 0:   02
|    byte 1:   Device (0-5)
|    byte 2:   Minor Revision Code: 8-bit integer value: YY=0-99
|    byte 3:   Major Revsion
|              bits 3.3-3.0: Major revision code: X=0-9
|              bits 3.7-3.4: reserved
|    byte 4:   LSB of YMD code
|    byte 5:   MSB of YMD code
|              bits 5.7-5.1 = Year, 7-bit integer, with base year 2002:
|                             0=2002, 1=2003, 127=2127
|              bits 5.0-4.5 = Month, 4-bit integer:
|                             1=Jan.. 12=Dec
|              bits 4.4-4.0 = Day of Month, 5-bit integer
|                             1=day #1,  31=day #31
|    byte 6:   LSB of unit serial number
|    byte 7:   MSB of unit serial number
|
|  Command 03 - Set Configuration Parameter
|  ----------------------------------------
|  Command Pkt:
|    byte 0:   03  - set config parameter
|    byte 1:   00
|    byte 2:   parameter number (0..127)
|    byte 3:   00
|    byte 4:   New Parameter Value, LSB
|    byte 5:   New Parameter Value, MSB
|    byte 6:   00
|    byte 7:   00
|
|  Response:
|    byte 0:   03 - Report updated config value
|    byte 1:   00
|    byte 2:   Parameter number (0..127)
|    byte 3:   00
|    byte 4:   New Parameter Value, LSB
|    byte 5:   New Parameter Value, MSB
|    byte 6:   00
|    byte 7:   00
|
|
|  Command 04 - Get Configuration Parameter
|  ----------------------------------------
|  Command Pkt:
|    byte 0:   04  - get config parameter
|    byte 1:   0 = current value, 1 = default value
|    byte 2:   parameter number (0..127)
|    byte 3:   00
|    byte 4:   00
|    byte 5:   00
|    byte 6:   00
|    byte 7:   00
|
|  Response:
|    byte 0:   04 - Report current config value
|    byte 1:   0 = current value, 1 = default value
|    byte 2:   Parameter number (0..127)
|    byte 3:   00
|    byte 4:   Current Parameter Value, LSB
|    byte 5:   Current Parameter Value, MSB
|    byte 6:   00
|    byte 7:   00
|
|  Command 20 - Set SW LOCK
|  ----------------------------------------
|  Command Pkt:
|    byte 0:   20h  - ACT_SW_LOCK
|    byte 1:   0
|    byte 2:   SW Lock:
|                  0 = Unlock, 1 = lock
|    byte 3:   00
|    byte 4:   00
|    byte 5:   00
|    byte 6:   00
|    byte 7:   00
|
|  Response:
|    byte 0:   20h - Report new SW LOCK
|    byte 1:   0
|    byte 2:   SW Lock: 0=Unlock, 1=Lock
|    byte 3:   00
|    byte 4:   00
|    byte 5:   00
|    byte 6:   00
|    byte 7:   00
|
|  Command 21 - Set RUN Mode
|  ----------------------------------------
|  Command Pkt:
|    byte 0:   21h  - ACT_RUN_MODE
|    byte 1:   0
|    byte 2:   Runmode: 0=Setup Mode, 1=Run Mode
|    byte 3:   00
|    byte 4:   00
|    byte 5:   00
|    byte 6:   00
|    byte 7:   00
|
|  Response:
|    byte 0:   21h - Report new Run Mode
|    byte 1:   0
|    byte 2:   Runmode: 0=Setup Mode, 1=Run Mode
|    byte 3:   00
|    byte 4:   00
|    byte 5:   00
|    byte 6:   00
|    byte 7:   00
|
|  Command 22 - Clear Faults
|  ----------------------------------------
|  Command Pkt:
|    byte 0:   22h  - ACT_CLR_FLT
|    byte 1:   0
|    byte 2:   00
|    byte 3:   00
|    byte 4:   00
|    byte 5:   00
|    byte 6:   00
|    byte 7:   00
|
|  Response:
|    byte 0:   22h - Report Faults
|    byte 1:   0
|    byte 2:   ELCS Fault Code
|    byte 3:   00
|    byte 4:   00
|    byte 5:   00
|    byte 6:   00
|    byte 7:   00
|
|  Command 23 - Set Digital Output
|  ----------------------------------------
|  Command Pkt:
|    byte 0:   23h  - ACT_SET_DOUT
|    byte 1:   0
|    byte 2:   Port: 0-15
|    byte 3:   Output Number: 0-3
|    byte 4:   State: 0=Off, 1=On
|    byte 5:   00
|    byte 6:   00
|    byte 7:   00
|
|  Response:
|    byte 0:   23h - Report DOUT
|    byte 1:   0
|    byte 2:   Port: 0-15
|    byte 3:   Output Number: 0-3
|    byte 4:   New State: 0=Off, 1=On
|    byte 5:   00
|    byte 6:   00
|    byte 7:   00
|
|  Command 24 - Pulse Digital Output
|  ----------------------------------------
|  Command Pkt:
|    byte 0:   24h  - ACT_PLS_DOUT
|    byte 1:   0
|    byte 2:   Port: 0-15
|    byte 3:   Output Number: 0-3
|    byte 4:   State: 0=low (on-off-on), 1=High (Off-on-Off)
|    byte 5:   Duration: 0-255ms
|    byte 6:   00
|    byte 7:   00
|
|  Response:
|    byte 0:   24h - Report Pulse Action
|    byte 1:   0
|    byte 2:   Port: 0-15
|    byte 3:   Output Number: 0-3
|    byte 4:   Cmded State: 0=low (on-off-on), 1=High (Off-on-Off)
|    byte 5:   Duration: 0-255ms
|    byte 6:   00
|    byte 7:   00
|
|  Command 25 - Set Lock Enables
|  ----------------------------------------
|  Command Pkt:
|    byte 0:   25h  - ACT_SET_ENB
|    byte 1:   0
|    byte 2:   Enables: 1-8  0=Disable, 1=Enable
|    byte 3:   Enables: 9-16
|    byte 4:   00
|    byte 5:   00
|    byte 6:   00
|    byte 7:   00
|
|  Response:
|    byte 0:   25h - report Enables
|    byte 1:   0
|    byte 2:   New Enables: 1-8  0=Disable, 1=Enable
|    byte 3:   New Enables: 9-16
|    byte 4:   00
|    byte 5:   00
|    byte 6:   00
|    byte 7:   00
|
|  Command 26 - Set Port Config
|  ----------------------------------------
|  Command Pkt:
|    byte 0:   26h  - ACT_SET_CFG
|    byte 1:   0
|    byte 2:   Port: 0-15
|    byte 3:   Sel: 0=Part1       1=Part2
|    byte 4:   Device ID, LSB     Rsv1
|    byte 5:   Device ID, MSB     Rsv2
|    byte 6:   EStop Cap          Rsv3
|    byte 7:   Lock Cap           Rsv4
|
|  Response:
|    byte 0:   26h - report Port Config
|    byte 1:   0
|    byte 2:   Port: 0-15
|    byte 3:   Sel: 0=Part1       1=Part2
|    byte 4:   Device ID, LSB     Rsv1
|    byte 5:   Device ID, MSB     Rsv2
|    byte 6:   EStop Cap          Rsv3
|    byte 7:   Lock Cap           Rsv4
|
|  Command 27 - Get Port Config
|  ----------------------------------------
|  Command Pkt:
|    byte 0:   27h  - ACT_GET_CFG
|    byte 1:   Sel: 0=Part1       1=Part2
|    byte 2:   Port: 0-15
|    byte 3:   0
|    byte 4:   0
|    byte 5:   0
|    byte 6:   0
|    byte 7:   0
|
|  Response:
|    byte 0:   27h - report Port Config
|    byte 1:   Sel: 0=Part1       1=Part2
|    byte 2:   Port: 0-15
|    byte 3:   0
|    byte 4:   Device ID, LSB     Rsv1
|    byte 5:   Device ID, MSB     Rsv2
|    byte 6:   EStop Cap          Rsv3
|    byte 7:   Lock Cap           Rsv4
|
|  Command 28 - Save Port Config to NVRAM
|  ----------------------------------------
|  Command Pkt:
|    byte 0:   28h  - ACT_SAV_PCFG
|    byte 1:   0
|    byte 2:   0
|    byte 3:   0
|    byte 4:   0
|    byte 5:   0
|    byte 6:   0
|    byte 7:   0
|
|  Response:
|    byte 0:   28h -ACT_SAV_PCFG
|    byte 1:   0
|    byte 2:   0
|    byte 3:   0
|    byte 4:   0
|    byte 5:   0
|    byte 6:   0
|    byte 7:   0
|
|  Command 29 - Clear RESET Flag
|  ----------------------------------------
|  Command Pkt:
|    byte 0:   29h  - ACT_CLR_RST
|    byte 1:   0
|    byte 2:   0
|    byte 3:   0
|    byte 4:   0
|    byte 5:   0
|    byte 6:   0
|    byte 7:   0
|
|  Response:
|    byte 0:   29h -
|    byte 1:   0
|    byte 2:   0
|    byte 3:   0
|    byte 4:   0
|    byte 5:   0
|    byte 6:   0
|    byte 7:   0
|
|  Command 2A - Resend all CAN data
|  ----------------------------------------
|  Command Pkt:
|    byte 0:   2Ah  - ACT_RESEND
|    byte 1:   0
|    byte 2:   0
|    byte 3:   0
|    byte 4:   0
|    byte 5:   0
|    byte 6:   0
|    byte 7:   0
|
|  Response:
|    byte 0:   2Ah -
|    byte 1:   0
|    byte 2:   0
|    byte 3:   0
|    byte 4:   0
|    byte 5:   0
|    byte 6:   0
|    byte 7:   0
|
|---------------------------------------------------------------
*/
int can_send_act(
        unsigned short cmd,
        unsigned short subcmd,
        unsigned short val1,
        unsigned short val2,
        unsigned short val3)
{
    if(Can_Tx_Busy || Can_Act_Busy)
        return(0);    // don't come here if busy...


    if(can_verbose > 3){
        log_printf("CAN Act, cmd:%02Xh  sub:%02Xh  val1:%04Xh val2:%04Xh val3:%04Xh",
                cmd, subcmd, val1, val2, val3);
    }


    Tx_MsgObj.ulMsgID = NC8_ID;    // 0x208
    Can_Act_Cmd = cmd;   // keep for later debug.
    Can_Tx_Buf[0] = cmd & 0xFF;
    Can_Tx_Buf[1] = subcmd & 0xFF;
    Can_Tx_Buf[2] = LOWBYTE(val1);
    Can_Tx_Buf[3] = HIGHBYTE(val1);
    Can_Tx_Buf[4] = LOWBYTE(val2);
    Can_Tx_Buf[5] = HIGHBYTE(val2);
    Can_Tx_Buf[6] = LOWBYTE(val3);
    Can_Tx_Buf[7] = HIGHBYTE(val3);

    Can_Act_Busy = 1;
    Can_Act_Tmr = 0;


    can_send();

    return(1);
}

/*
|---------------------------------------------------------------
|   CAN_DECOCE_EC8() - decode EC8 action response message
|---------------------------------------------------------------
*/
void can_decode_ec8(unsigned char msgbuf[])
{

    unsigned short rsp;
    unsigned short subcmd;
    unsigned short data1;
    unsigned short data2;
    unsigned short data3;
    unsigned short ch;
    int change;


    rsp = msgbuf[0];
    subcmd = msgbuf[1];
    data1 = (WORD)msgbuf[2] + ((WORD)(msgbuf[3])<<8);
    data2 = (WORD)msgbuf[4] + ((WORD)(msgbuf[5])<<8);
    data3 = (WORD)msgbuf[6] + ((WORD)(msgbuf[7])<<8);

    if(can_verbose > 3){
        log_printf("CAN Act, rsp:%02Xh  sub:%02Xh  dat1:%04Xh dat2:%04Xh dat3:%04Xh",
                rsp, subcmd, data1, data2, data3);
    }



    switch(rsp){
       // case ACT_NOP:  /* 0x00 */

       case ACT_RST:  /* 0x01 */
            log_printf("EC Reset");
            break;

        case ACT_GET_VER:  /* 0x02 */
            // Store & print version
            can_set_vers(msgbuf);
            break;

        case ACT_SET_CFG:  /* 0x03 */
        case ACT_GET_CFG:  /* 0x04 */
#if 0  /* handled by get/set cfg routines */
            log_printf("CFG %03X [%d] = %d [%04X]",
                id, data1, data2, data2);
#endif
            break;

        case ACT_SW_LOCK:  /* 0x20 Software Interlock Heartbeat */
            break;

        case ACT_RUN_MODE:  /* 0x21 Set Setup/Run Mode */
            break;

        case ACT_CLR_FLT:  /* 0x22 Clear Faults */
            break;

        case ACT_SET_DOUT:  /* 0x23 Set Digital Outputs */
            break;

        case ACT_PLS_DOUT:  /* 0x24 Pulse Digital Outputs */
            break;

        case ACT_SET_ENB:  /* 0x25 Set Lock Enables */
            /* New Enable status is returned
            |  Response:
            |    byte 0:   25h - report Lock Enables
            |    byte 1:   0
            |    byte 2:   New Enables: 1-8  0=Disable, 1=Enable
            |    byte 3:   New Enables: 9-16
            |    byte 4:   0
            |    byte 5:   0
            |    byte 6:   0
            |    byte 7:   0
            */
            can_flush_db1_fifo();  // flush all DB1 messages in RX FIFO's
            dib_set_enb(data1);  // Store these in DIB status, to return to UCC
            break;

        case ACT_SET_PCFG:  /* 0x26 Set Port Config */
        case ACT_GET_PCFG:  /* 0x27 Get Port Config */
            /* Both cmds return the parital port configuration.
            |  Save in status array.
            |  Response:
            |    byte 0:   26h - report Port Config
            |    byte 1:   Sel: 0=Part1       1=Part2
            |    byte 2:   Port: 1-16
            |    byte 3:   0
            |    byte 4:   Device ID, LSB     Rsv1
            |    byte 5:   Device ID, MSB     Rsv2
            |    byte 6:   EStop Cap          Rsv3
            |    byte 7:   Lock Cap           Rsv4
            */
            ch = msgbuf[2];
            change = 0;
            if(subcmd){  // part 2 values
                if(dib_port_cfg[ch].cfg_rsv1 != data2){
                    dib_port_cfg[ch].cfg_rsv1 = data2;
                    change = 1;
                }
                if(dib_port_cfg[ch].cfg_rsv2 != data3){
                    dib_port_cfg[ch].cfg_rsv2 = data3;
                    change = 1;
                }
                if(can_verbose > 2){
                    log_newline();
                    dib_shw_cfg(ch);
                }
            }
            else {   // part 1 values
                if(dib_port_cfg[ch].cfg_id != data2){
                    dib_port_cfg[ch].cfg_id = data2;
                    change = 1;
                }
                if(dib_port_cfg[ch].cfg_escap != msgbuf[6]){
                    dib_port_cfg[ch].cfg_escap = msgbuf[6];
                    change = 1;
                }
                if(dib_port_cfg[ch].cfg_lkcap != msgbuf[7]){
                    dib_port_cfg[ch].cfg_lkcap = msgbuf[7];
                    change = 1;
                }
            }
            if(change)
                dib_stat[ch].change_flags |= DIB_CHG_CFG;

            port_cfg_cnt++;  // next of 32 parts
            break;

        case ACT_SAV_PCFG:  /* 0x28 Save Port Config to NV */
            break;

        case ACT_CLR_RST:
            port_cfg_cnt++;   // next part of INIT
            break;

        case ACT_RESEND:  /* 0x2A Resend all CAN data */
            break;


        default:
            log_printf("CANAct, rsp:%02bXh sub:%02bXh",
                rsp, subcmd);
            console_printf(" Val1:% 5d[%04X]",
                data1, data1);
            console_printf(" Val2:% 5d[%04X]",
                data2, data2);
            console_printf(" Val3:% 5d[%04X]",
                data3, data3);
            break;

    }




}

/*
|---------------------------------------------------------------------
|    CAN_ACT_IDLE() - true when OK to send ACT message
|---------------------------------------------------------------------
*/
int can_act_idle(void){
    if(!Can_Tx_Busy && !Can_Act_Busy)
        return(1);
    else
        return(0);  // not ready for ACT cmd
}


/*
|---------------------------------------------------------------------
|    CAN_ACT_WAIT() - wait for ACT cmd to complete
|---------------------------------------------------------------------
*/
void can_act_wait(void){
    /* Now wait for response */
    while(Can_Tx_Busy  || Can_Act_Busy){
        if(gul_TickFlag){   // every 10mS
            gul_TickFlag = 0;
            can_task_update();
            // includes 500ms Can_Act_Busy timeout
            wdog_clear();
        }
    }
}


/*
|---------------------------------------------------------------------
|    CAN_SET_VERS() - save version data
|  Pass msg:
|    byte 0:   02
|    byte 1:   Device (0-5)
|    byte 2:   Minor Revision Code: 8-bit integer value: YY=0-99
|    byte 3:   Major Revision
|              bits 3.3-3.0: Major revision code: X=0-9
|              bits 3.7-3.4: reserved
|    byte 4:   LSB of YMD code
|    byte 5:   MSB of YMD code
|              bits 5.7-5.1 = Year, 7-bit integer, with base year 2002:
|                             0=2002, 1=2003, 127=2127
|              bits 5.0-4.5 = Month, 4-bit integer:
|                             1=Jan.. 12=Dec
|              bits 4.4-4.0 = Day of Month, 5-bit integer
|                             1=day #1,  31=day #31
|    byte 6:   LSB of unit serial number
|    byte 7:   MSB of unit serial number
|---------------------------------------------------------------------
*/
void can_set_vers(BYTE msgbuf[])
{
    tDevVers *pvers;

    // store in selected structure
    switch(msgbuf[1]){
    case 0:  // EC App
        pvers = &ec_vers;
        break;
    case 1:  // EC Boot
        pvers = &ec_boot_vers;
        break;
    case 4:  // FP App
        pvers = &fp_vers;
        break;
    case 5:  // FP Boot
        pvers = &fp_boot_vers;
        break;
    default:
    case 2:  // NC App
    case 3:  // NC Boot
        return;  // don't store anywhere
        break;
    }

    // decode into version structure
    pvers->minor = msgbuf[2];
    pvers->major = msgbuf[3] & 0x0F;
    pvers->day = msgbuf[4] & 0x1F;
    pvers->month = ((msgbuf[4] & 0xE0)>>5)
            | ((msgbuf[5] & 0x01)<<3);
    pvers->year = (msgbuf[5] & 0xFE) >> 1;
    pvers->serno = msgbuf[6] | (msgbuf[7] << 8);

    // Show version
    log_newline();
    shw_ver(dev_vers_nam[msgbuf[1]], pvers);
}


/*
|----------------------------------------------------------------
|  CAN_GET_ES_VER()  - read Version from ES
|
|  Read version data from Display
|
|----------------------------------------------------------------
*/
int can_get_es_ver(
        unsigned short sel       // 0:App, 1:Boot
        )  // return 0=failed, 1=success
{
    // ensure all other can messages are sent
    can_act_wait();     // wait for complete

    can_send_act(ACT_GET_VER, sel, 0, 0, 0);

    return(1);  // success
}


/*
|----------------------------------------------------------------
|  CAN_RST_DS()  - Reset Display
|
|----------------------------------------------------------------
*/
unsigned short can_rst_ds(void)
{
    if(Can_Tx_Busy  || Can_Act_Busy)
        return(0);

    Can_Tx_Buf[0] = ACT_RST;
    Can_Tx_Buf[1] = 0;
    Can_Tx_Buf[2] = 0xAA;
    Can_Tx_Buf[3] = 0x55;
    Can_Tx_Buf[4] = 0;
    Can_Tx_Buf[5] = 0;
    Can_Tx_Buf[6] = 0;
    Can_Tx_Buf[7] = 0;

    can_send_nc9();

    return(1);

    // handle device response in CAN_UPDATE

}


/*
|----------------------------------------------------------------
|  CAN_GET_DS_VER()  - read Version from DS
|
|  Read version data from Display
|
|----------------------------------------------------------------
*/
int can_get_ds_ver(
        unsigned short sel       // 0:App, 1:Boot
        )  // return 0=failed, 1=success
{
    // ensure all other can messages are sent
    can_act_wait();     // wait for complete

    // Sen ACTION message
    Can_Tx_Buf[0] = ACT_GET_VER;
    if(sel)
        Can_Tx_Buf[1] = 1;  // BOOT
    else
        Can_Tx_Buf[1] = 0;  // APP
    Can_Tx_Buf[2] = 0;
    Can_Tx_Buf[3] = 0;
    Can_Tx_Buf[4] = 0;
    Can_Tx_Buf[5] = 0;
    Can_Tx_Buf[6] = 0;
    Can_Tx_Buf[7] = 0;

    can_send_nc9();

    return(1);  // success
}

/*
|----------------------------------------------------------------
|  CAN_SEND_NC9()  - send ACTION message to Display
|
|  Command Format:
|   can_tx_buf[0]:   Cmd:  Action Command
|   can_tx_buf[1]:   SubCmd:  Sub command
|   can_tx_buf[2]:   parameter 1 LSB
|   can_tx_buf[3]:   parameter 1 MSB
|   can_tx_buf[4]:   parameter 2 LSB
|   can_tx_buf[5]:   parameter 2 MSB
|   can_tx_buf[6]:   parameter 3 LSB
|   can_tx_buf[7]:   parameter 3 MSB
|
|  Pass:  Can_Tx_Buf[] prefilled with action command
|
|  Command Types:
|    00      No Operation - echo back data values
|    01      Reset - Execute software reset
|    02      Get Version
|    03      Set Config Parameter
|    04      Get Config Parameter
|
|  Data values vary according to the command type.
|
|  Command 01 - NOP
|  ---------------------------
|  Command Pkt:
|    Byte 0: 0 = ACT_NOP
|    byte 1:   data 1
|    byte 2:   data 2
|    byte 3:   data 3
|    byte 4:   data 4
|    byte 5:   data 5
|    byte 6:   data 6
|    byte 7:   data 7
|
|  Response:
|    Byte 0:   0 = ACT_NOP
|    byte 1:   data 1 (ech0)
|    byte 2:   data 2 (echo)
|    byte 3:   data 3 (echo)
|    byte 4:   data 4 (echo)
|    byte 5:   data 5 (echo)
|    byte 6:   data 6 (echo)
|    byte 7:   data 7 (echo)
|
|  Command 01 - Reset
|  ---------------------------
|  Command Pkt:
|    Byte 0:   1 = ACT_RST
|    byte 1:   0
|    byte 2:   AA    must be AA
|    byte 3:   55    must be 55
|    byte 4:   00
|    byte 5:   00
|    byte 6:   00
|    byte 7:   00
|
|  Response:
|    Byte 0:   1 = ACT_DS_RST
|    byte 1:   00
|    byte 2:   AA
|    byte 3:   55
|    byte 4:   00
|    byte 5:   00
|    byte 6:   00
|    byte 7:   00
|  Response packet is sent prior to reset execution.
|
|  Command 02 - Get Version
|  ---------------------------------
|  Command Pkt:
|    Byte 0:   2 = ACT_GET_VER
|    byte 1:   sel: 0=APP, 1=Boot
|    byte 2:   00
|    byte 3:   00
|    byte 4:   00
|    byte 5:   00
|    byte 6:   00
|    byte 7:   00
|
|  Response:
|    Byte 0:   2 = ACT_GET_VER
|    byte 1:   sel: 0=App, 1=Boot
|    byte 2:   Minor Revision Code: 8-bit integer value: YY=0-99
|    byte 3:   Major Revision
|              bits 3.3-3.0: Major revision code: X=0-9
|              bits 3.7-3.4: reserved
|    byte 4:   LSB of YMD code
|    byte 5:   MSB of YMD code
|              bits 5.7-5.1 = Year, 7-bit integer, with base year 2002:
|                             0=2002, 1=2003, 127=2127
|              bits 5.0-4.5 = Month, 4-bit integer:
|                             1=Jan.. 12=Dec
|              bits 4.4-4.0 = Day of Month, 5-bit integer
|                             1=day #1,  31=day #31
|    byte 6:   LSB of unit serial number
|    byte 7:   MSB of unit serial number
|
|  Command 03 - Set Configuration Parameter
|  ----------------------------------------
|  Command Pkt:
|    Byte 0:   3 = ACT_SET_CFG
|    byte 1:   0
|    byte 2:   parameter number (0..127)
|    byte 3:   00
|    byte 4:   New Parameter Value, LSB
|    byte 5:   New Parameter Value, MSB
|    byte 6:   00
|    byte 7:   00
|
|  Response:
|    Byte 0:   3 = ACT_SET_CFG
|    byte 1:   0
|    byte 2:   Parameter number (0..127)
|    byte 3:   00
|    byte 4:   New Parameter Value, LSB
|    byte 5:   New Parameter Value, MSB
|    byte 6:   00
|    byte 7:   00
|
|
|  Command 04 - Get Configuration Parameter
|  ----------------------------------------
|  Command Pkt:
|    Byte 0:   4 = ACT_GET_CFG
|    byte 1:   sel: 0=Current Value, 1=Default Value
|    byte 2:   parameter number (0..127)
|    byte 3:   00
|    byte 4:   00
|    byte 5:   00
|    byte 6:   00
|    byte 7:   00
|
|  Response:
|    Byte 0:   4 = ACT_GET_CFG
|    byte 1:   sel: 0=Current Value, 1=Default Value
|    byte 2:   Parameter number (0..127)
|    byte 3:   00
|    byte 4:   Current Parameter Value, LSB
|    byte 5:   Current Parameter Value, MSB
|    byte 6:   00
|    byte 7:   00
|
|
|----------------------------------------------------------------
*/
void can_send_nc9(void)
{
    unsigned dat1, dat2, dat3;


    if(Can_Act_Busy || Can_Tx_Busy){
        log_printf("CanAct Overrun, NC9 Cmd:%02Xh", Can_Tx_Buf[0]);
        return;
    }

    Can_Act_Tmr = 0;

    Can_Act_Cmd = Can_Tx_Buf[0];   // remember Action

    Can_Act_Busy = 1;

    Tx_MsgObj.ulMsgID = NC9_ID;    // 0x209

    if(can_verbose > 2) {
        dat1 = Can_Tx_Buf[2] + ((unsigned)Can_Tx_Buf[3]<<8);
        dat2 = Can_Tx_Buf[4] + ((unsigned)Can_Tx_Buf[5]<<8);
        dat3 = Can_Tx_Buf[6] + ((unsigned)Can_Tx_Buf[7]<<8);
        log_printf("ACT NC9: cmd:%02Xh sel:%02Xh d1:%04X d2:%04X d3:%04X\n",
                Can_Act_Cmd, Can_Tx_Buf[1], dat1, dat2, dat3);
    }

    can_send();

}


/*
|---------------------------------------------------------------
|   CAN_DECODE_DS4() -  decode and process CAN Act responses from DS
|
|---------------------------------------------------------------
*/
void can_decode_ds4(unsigned char msg_buf[])
{
    unsigned short rsp;
    unsigned short subcmd;
    unsigned short data1;
    unsigned short data2;
    unsigned short data3;

    // Save Global Response Values
    rsp = msg_buf[0];
    subcmd = msg_buf[1];
    data1 = (short)msg_buf[2] + (((short)msg_buf[3])<<8);
    data2 = (short)msg_buf[4] + (((short)msg_buf[5])<<8);
    data3 = (short)msg_buf[6] + (((short)msg_buf[7])<<8);

    if(can_verbose > 3){
        log_printf("CAN DS4, rsp:%02Xh  sub:%02Xh  dat1:%04Xh dat2:%04Xh dat3:%04Xh",
                rsp, subcmd, data1, data2, data3);
    }


    switch(rsp){
        case ACT_NOP:   // 0x00 NoOp - echo data
            log_printf("ACT DS4 NOP");
            break;

        case ACT_RST:    // 0x01 Reset device
            log_printf("ACT Reset DS");
            break;

        case ACT_GET_VER:  //  0x02 request APP Version
            // substitute FP device codes
            if(subcmd == 0)
                msg_buf[1] = 4;  // FP App
            else
                msg_buf[1] = 5;  // FP Boot
            can_set_vers(msg_buf);
            break;

        // these are handled directly in respective CMD senders..
        //case ACT_SET_CFG:   // 0x03 Set Config parameter
        //case ACT_GET_CFG:   // 0x04 Get Config Parameter
        //case ACT_GET_CFG_DEF:  // 0x05 Get Config Default
        //    break;

        default:
            break;
    }

}


