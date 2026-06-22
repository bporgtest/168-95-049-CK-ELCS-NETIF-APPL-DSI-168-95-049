/*
|==========================================================
|   Device.H  -  Device Utility Defines
|==========================================================
*/

#ifndef DIB_H_
#define DIB_H_

//  *** Global Values ***
//  These values are owned by DIB.C module and
//  are "extern" to other modules.
//
#ifdef DIB_C
  #define  _EXTRN_            // inside DIB.C module
#else
  #define  _EXTRN_  extern    // all other modules
#endif


#define  NUM_DIB_CH   16

//
// Structure to hold DIB status
//
typedef struct {
    BYTE es_stat;         // Estop status
    BYTE lk_stat;         // Lock status
    BYTE dio_stat;        // DIO Status
    BYTE comm_stat;       // Comm Status
    BYTE devst;           // Device State Machine level
    WORD fault;           // fault value
    BYTE loc_estop;       // 0:No ES, 1:Estop On, 2:Estop Off
    BYTE loc_lock;        // 0:no lock, 1:Lock On, 2:Lock Off, 3:Lock bypassed
    BYTE link;            // 0:no dev, 1:dev init, 2:dev OK, 3:dev fault
    BYTE ready;           // 0:not ready, 1:Ready for system run
    BYTE cfg_valid;       // 0:port config is invalid, 1:port config is valid
    BYTE aux1;            // Aux Byte #1 - V24 x0.1V
    BYTE aux2;            // Aux Byte #2 - VAMM x0.1V
    BYTE aux3;            // Aux Byte #3
// Local Values
    BYTE change_flags;    // bit0: Status Change, bit 1:cfg change, bit2:DevProp
}  tDIB_STAT_REC;

// es_stat
#define  DIB_LOOP_ES   0x01  //   Bit 0 [0x01] = LOOP_ES, state of ES continuity loop, 0=Loop Open (not connected), 1=Loop closed (device connected)
#define  DIB_DEV_ES    0x02  //   Bit 1 [0x02] = DEV_ES, state of ES at device, 0=Run (relay on), 1=Stop (relay off)
#define  DIB_LOC_ES    0x04  //   Bit 2 [0x04] = LOC_ES, state of Local ES input from device, 0=Run (+24V present), 1=Stop
#define  DIB_SYS_ES    0x08  //   Bit 3 [0x08] = SYS_ES, state of ES output to device, 0=Run (+24V present), 1=Stop
#define  DIB_ES_BYPASS 0x10  //   Bit 4 [0x10] = ES_BYPASS, state of internal ES Bypass, 0=Open (normal, 1=Closed (bypassed)
#define  DIB_ES_5      0x20  //   Bit 5 [0x20] = spare
#define  DIB_ES_6      0x40  //   Bit 6 [0x40] = spare
#define  DIB_ES_7      0x80  //   Bit 7 [0x80] = spare

// lk_stat
#define  DIB_LOOP_LOCK 0x01  //   Bit 0 [0x01] = LOOP_LOCK, state of Lock continuity loop, 0=Loop Open (not connected), 1=Loop Closed (device connected)
#define  DIB_DEV_LOCK  0x02  //   Bit 1 [0x02] = DEV_LOCK, state of System Lock at device, 0=UnLock, 1=Lock
#define  DIB_LOC_LOCK  0x04  //   Bit 2 [0x04] = LOC_LOCK, state of Local Lock from device, 0=UnLock, 1=Lock
#define  DIB_SYS_LOCK  0x08  //   Bit 3 [0x08] = SYS_LOCK, state of System Lock going to device, 0=UnLock, 1=Lock
#define  DIB_LK_ENB    0x10  //   Bit 4 [0x10] = Lock Enable (current mode), 1=Enabled, 0=Disabled
#define  DIB_REM_ENB   0x20  //   Bit 5 [0x20] = Remote Lock Enable, 1=Enabled, 0=Disabled
#define  DIB_LK_6      0x40  //   Bit 6 [0x40] = spare
#define  DIB_LK_7      0x80  //   Bit 7 [0x80] = spare

//  dio_stat
#define  DIB_DIN_1    0x01     // Bit 0 [0x01] = DIn 1, 0=Off (high), 1=On (low)
#define  DIB_DIN_2    0x02     // Bit 1 [0x02] = DIn 2, 0=Off (high), 1=On (low)
#define  DIB_DIN_3    0x04     // Bit 2 [0x04] = DIn 3, 0=Off (high), 1=On (low)
#define  DIB_DIN_4    0x08     // Bit 3 [0x08] = DIn 4, 0=Off (high), 1=On (low)
#define  DIB_DOUT_1   0x10     // Bit 4 [0x10] = DOut 1, 0=Off (high), 1=On (low)
#define  DIB_DOUT_2   0x20     // Bit 5 [0x20] = DOut 2, 0=Off (high), 1=On (low)
#define  DIB_DOUT_3   0x40     // Bit 6 [0x40] = DOut 3, 0=Off (high), 1=On (low)
#define  DIB_DOUT_4   0x80     // Bit 7 [0x80] = DOut 4, 0=Off (high), 1=On (low)

// comm_stat
#define  DIB_COMM_OK          0x01    // 1=Comm connection is active
#define  DIB_COMM_ID          0x02    // 1=Device ID Data has been sent
#define  DIB_COMM_CFG         0x04    // 1=DIB CFG data has been sent
#define  DIB_COMM_RSV3        0x08
#define  DIB_COMM_RSV2        0x10
#define  DIB_COMM_RSV1        0x20
#define  DIB_COMM_RST_EVT     0x40    // 1=Reset Occurrred
#define  DIB_COMM_TMOUT_EVT   0x80    // 1=Comm Timeout Event Occurred


// devst
#define  DEV_NODEVICE_ST   0   // No Device
#define  DEV_FAULT_ST      1   // Fault state
#define  DEV_SVC_ST        2   // Service State
#define  DEV_INIT_ST       3   // Initializing
#define  DEV_NOTUSED_ST    4   // Device Not Used
#define  DEV_STANDBY_ST    5   // Standby
#define  DEV_NO_LOC_ST     6   // No Local ESTOP or LOCK State
#define  DEV_LOC_ESTOP_ST  7   // Local E-Stop State
#define  DEV_ESTOP_CLR_ST  8   // Local E-Stop Clear (no Lock) State
#define  DEV_LOCK_DIS_ST   9   // Lock Disabled State
#define  DEV_LOC_LOCK_ST  10   // Local Lock State
#define  DEV_UNLOCK_ST    11   // Unlocked State
#define  DEV_UNKNOWN_ST   12   // Bad State

// loc_estop
#define  DIB_LOCES_NONE    0   // No ES
#define  DIB_LOCES_ON      1   // Estop ON
#define  DIB_LOCES_OFF     2   // Estop Off

// loc_lock
#define  DIB_LOCLK_NONE    0   // No Lock
#define  DIB_LOCLK_ON      1   // Lock ON
#define  DIB_LOCLK_OFF     2   // Lock Off
#define  DIB_LOCLK_BYP     3   // Lock Bypassed

// link
#define  DIB_LINK_NONE     0   // No Device
#define  DIB_LINK_INIT     1   // Device Init
#define  DIB_LINK_OK       2   // Device OK
#define  DIB_LINK_FLT      3   // Device fault

// change_flags
#define  DIB_CHG_STAT     0x01  // 1=PORT Status change since last report
#define  DIB_CHG_CFG      0x02  // 1=PORT Config change since last report
#define  DIB_CHG_PROP     0x04  // 1=Device Property change since last report

//
//  Hold DB3 DIB Reported Configuration
//
// *** Need to add SERNO ***
typedef struct {
    // Values from Device
    WORD id;         // Detected Device ID
    BYTE estop_cap;
    BYTE lock_cap;
    BYTE resv_1;
    BYTE resv_2;
    BYTE resv_3;
    BYTE resv_4;
    char name[21];   // Device Name String
    BYTE name_new;   // 1=Name has changed
}  tDIB_CFG_REC;

// estop_cap
#define  ESCAP_GEN_1         0x01    // Device generates Local ES #1
#define  ESCAP_GEN_2         0x02    // Device generates Local ES #2
#define  ESCAP_GEN_3         0x04    // Device generates Local ES #3
#define  ESCAP_GEN_4         0x08    // Device generates Local ES #4
#define  ESCAP_REQUIRED      0x10    // Device requires System E-Stop
#define  ESCAP_STAT_AVAIL    0x20    // Device provides System E-Stop status
#define  ESCAP_RST_TO_CLR    0x40    // Device requires reset to clear Local E-stop
#define  ESCAP_RSV_7         0x80    // Reserved

// lock_cap
#define  LKCAP_GEN           0x01    // Device can generate Local Lock
#define  LKCAP_REQUIRED      0x02    // Device requires System Lock
#define  LKCAP_STAT_AVAIL    0x04    // Device provides System Lock status
#define  LKCAP_RST_TO_CLR    0x08    // Device requires reset to clear Local Lock
#define  LKCAP_RSV_4         0x10    // Reserved
#define  LKCAP_RSV_5         0x20    // Reserved
#define  LKCAP_RSV_6         0x40    // Reserved
#define  LKCAP_RSV_7         0x80    // Reserved

typedef struct {
    // ELCC Port Configuration
    WORD cfg_id;          // ID for DIB
    BYTE cfg_escap;       // required ESTOP cap
    BYTE cfg_lkcap;       // required Lock Cap
    WORD cfg_rsv1;        // spare
    WORD cfg_rsv2;        // spare
}  tDIB_PORT_CFG_REC;


//
// Structures for DIB data
//
_EXTRN_  tDIB_STAT_REC  dib_stat[NUM_DIB_CH];
_EXTRN_  tDevVers  dib_vers[NUM_DIB_CH];
_EXTRN_  tDIB_CFG_REC  dib_cfg[NUM_DIB_CH];
_EXTRN_  tDIB_PORT_CFG_REC dib_port_cfg[NUM_DIB_CH];

_EXTRN_  tDIB_PORT_CFG_REC tds_port_cfg[NUM_DIB_CH];




// function prototypes
int dib_cmd(int argc, char *argv[]);
int dib_cfg_cmd(int argc, char *argv[]);

void dib_shw_ch(unsigned ch);
void dib_shw_stat(unsigned ch);
void dib_shw_cap(unsigned ch);
void dib_shw_can(unsigned ch);
void dib_shw_cfg(unsigned ch);

void dib_shw_ver(unsigned ch);
void dib_shw_name(unsigned ch);

void dib_shw_id(unsigned ch);
void dib_shw_es(unsigned ch);
void dib_shw_lk(unsigned ch);
void dib_shw_dio(unsigned ch);
void dib_shw_comm(unsigned ch);
void dib_shw_devst(unsigned ch);
void dib_shw_fault(unsigned ch);
void dib_shw_les(unsigned ch);
void dib_shw_llk(unsigned ch);
void dib_shw_link(unsigned ch);
void dib_shw_ready(unsigned ch);
void dib_shw_cfg_valid(unsigned ch);

void dib_shw_escap(unsigned ch);
void dib_shw_lkcap(unsigned ch);
void dib_shw_rcap1(unsigned ch);
void dib_shw_rcap2(unsigned ch);
void dib_shw_rcap3(unsigned ch);
void dib_shw_rcap4(unsigned ch);

void dib_set_enb(unsigned short enb);

#undef  _EXTRN_

#endif   // DIB_H
