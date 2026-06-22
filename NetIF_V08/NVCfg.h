/*
|-----------------------------------------
|   NVCfg.H - defines for NVCfg.C
|-----------------------------------------
*/

#ifndef NVCFG_H_
#define NVCFG_H_

#ifdef  NV_C
  #define   _EXTRN_          // inside NV.C
#else
  #define   _EXTRN_  extern  // all other modules
#endif


//
//  Stellaris 8962 has 256K Bytes of flash
//  from 0x0000.0000 to 0x0003.FFFF
//
//  We will use the top two 1K blocks for PB storage.
//       0x0003.C000 - 0x0003.FFFF:  Top 1K block
//       0x0003.8000 - 0x0003.BFFF:  2nd 1K block from top.
//
#define   NV_PB_START   0x00038000    // starting addr
#define   NV_PB_TOTAL   0x00008000    // total size used
#define   NV_PB_SIZE    512           // size of each block (bytes)
#define   NV_PB_NUM     4             // Number of blocks

/*
|    Array holds all raw NV data values in RAM.
|    Each value can be multiple bytes long.
*/
#define  NV_SIZE   NV_PB_SIZE
_EXTRN_  UINT8 nv_config[NV_SIZE];


/*
|    nv_config[] - Usage
*/
#define   NV_PB_BLK                0    //Holds sequence and checksum bytes used by PB routines, len = 2
#define   NV_DEF_VER               2    //NV Default version, (auto default load if newer), len=1
#define   NV_CAN_VERBOSE           3    //CAN Verbose Level, len=2
#define   NV_DBG_PRT               5    //Debug Print Flags, len=2
#define   NV_SVR_VERBOSE           7    //TCPIP Svr Verbose level, len=2
   // General Verbose Usage levels (0-5):
   //    0 = no debug printouts (quiet)
   //    1 = most basic printouts (state changes etc)
   //    2 = typical level, shows any value changes etc.
   //    3 = More detailed printouts
   //    4 = More yet
   //    5 = SHow highest level, raw data etc
#define   NV_SCK_TMOUT             9    //TCPIP Socket Timeout (x10ms), len = 2
#define   NV_TOD_INTV             11    //How often to show Time of Day (seconds), len = 2
#define   NV_GMT_OFFSET           13    //# of Hours ahead(+)/behind(-) GMT  (PST = -8hrs), len=2
#define   NV_SHW_SPM              15    // 1=Show Timestamp each LogPrintf, len=1
#define   NV_WDOG_MSEC            16    // Watchdog Period (msec) 0=Disable, len=2

// next                           18

/* Last 64 locations are reserved for values common to all Stellaris projects.  Mostly this includes
|  Ethernet config items etc.    These values are NOT normally updated by a default load, for example
|  when the DEF_VER changes.   Default load level 1 or 2 will update these.
*/
#define   NV_CFG_START           448

#define   NV_IP                  448    //Our IP, len=4 (binary format)
#define   NV_GATEWAY             452    //Gateway IP, len=4 (binary format)
#define   NV_TIMESVR             456    //TimeServer IP, len=4 (binary format)
#define   NV_FILESVR             460    //FileServer IP, len=4 (binary format)
#define   NV_NAMESVR             464    //NameServer IP, len=4 (binary format)
#define   NV_SUBNET_MASK         468    //Subnet Mask, len=4
#define   NV_DHCP_ENB            472    //DHCP mode, len=1 (0=static, 1=DHCP)
#define   NV_PHY_MODE            473    //phy mode, len=1 (0=10HD, 1=10FD, 2=100HD, 3=100FD, 4=auto)
/* next free   474 */

/* Remaining values will not be loaded with default load (except level 2) */
#define   NV_DEF_TOP             504    //Default load TOP

#define   NV_MAC_ADDR            504    //MAC HW Addr, len=6
#define   NV_SERNO               510    //Unit Serial Number (no auto load), len=2


/* This value supports automatic NVCFG default loads on startup
|  If the old NV_DEF_VER does not match the new default value, then
|  all application defaults are automatically loaded at startup.
|  Ethernet config and hardware values in the top 64 locations are
|  NOT updated by this automatic load.
*/
_EXTRN_  BYTE nv_def_ver   /* NV Default Version # */
   #ifdef NV_C
   = 1                /* change this value to force auto-update on next code load */
   #endif
   ;

/* Unit Serial Number */
_EXTRN_  unsigned short  nv_serno;



// Control Parameter Structure Definition
//   Used to store control parameter definitions
// Each NV parameter is defined with the following structure.
//
typedef struct {
   char  name[16];                     // parameter name (used for brief displays)
   char  desc[40];                     // parameter description
   unsigned  size;                     // data size  - 1 = byte,
                                       //              2 = word,
                                       //              4 = double word
                                       //              N = string
   void  *ram_ptr;                     // RAM address, NULL = none
   unsigned  nv_addr;                  // Non-volatile memory address
   int  min_data;                      // low limit
   int  max_data;                      // high limit
   int  def_data;                      // default value (must pt to value for size > 3)
   void  *def_val_ptr;                 // ptr to default value (non int types)
   unsigned  disp_format;              // display format (see format types below)
   unsigned  action;                   // Special Action Flag
                                       //   0 = none
                                       //   1 = Reboot (prompt for OK)
                                       //  others TBD
} CFG_DEF;


/* Display formatting types */
// Note: MSB set indicates unsigned
#define    INT8_FMT        0x00     // signed 8-bit decimal (+/-128)
#define    UINT8_FMT       0x81     // unsigned 8-bit (0..255)
#define    INT16_FMT       0x02     // signed 16-bit decimal (+/-32768)
#define    UINT16_FMT      0x83     // unsigned 16-bit (0..65535)
#define    INT32_FMT       0x06     // Signed 32-bit decimal Int (+/-21474836)
#define    UINT32_FMT      0x87     // unsigned 32-bit decimal int (0..4294967296)
#define    HEX8_FMT        0x88     // unsigned HEX BYTE (0x00..0xFF)
#define    HEX16_FMT       0x89     // unsigned HEX WORD  (0x0000..0xFFFF)
#define    HEX32_FMT       0x8B     // unsigned HEX DWORD (0x00000000..0xFFFFFFFF)
#define    STR_FMT         0x10     // null term string
//#define    IP_DOT_FMT      0x11     // IP2DOT string format
#define    IP_FMT          0x12     // IP DWORD format (Big Endian)
#define    MAC_FMT         0x13     // MAC2COLON format (6 bytes)
// #define    IP_MASK_FMT     0x14     // IP DWORD format (Little Endian)
#define    UNSIGNED_FMT    0x80     // Any unsigned format
#define    SKIP_FMT        0xF0     // Don't show on menu

/* Update ACTION types */
#define    NO_ACTION          0        // No action on update
#define    REBOOT_ACTION      1        // prompt for reboot action


_EXTRN_ unsigned nv_dbg_prt;

_EXTRN_ const CFG_DEF  cfg_param[]
// CFG_DEF  cfg_param[]
  #ifdef NV_C
   = {


   /*** General Parameters ***/
		   {
   /* Debug Print Enables */
   "DBG_PRT",                          /* variable name (15 char max) */
   "Debug Print Enables (bit mask) ",  /* Desc: (34 char max) */
   2,                                  /* data size */
   &nv_dbg_prt,                        /* RAM location */
   NV_DBG_PRT,                         /* NV Address */
   0,    0xFFFF,                       /* allowable data min, max */
   0,                                  /* default data */
   NULL,                               /* Default value */
   HEX16_FMT,                          /* display format */
   NO_ACTION,                          /* Action on update */
		   },

   {
   /* CAN Verbose Level */
   "CAN_VERBOSE",                      /* variable name (15 char max) */
   "CAN Debug Verbose Level (0-5) ",   /* Desc: (34 char max) */
   2,                                  /* data size */
   &can_verbose,                       /* RAM location */
   NV_CAN_VERBOSE,                     /* NV Address */
   0,    255,                          /* allowable data min, max */
   1,                                  /* default data */
   NULL,                               /* Default value */
   UINT8_FMT,                          /* display format */
   NO_ACTION,                          /* Action on update */
   },

   {
   /* SVR Verbose Level */
   "SVR_VERBOSE",                      /* variable name (15 char max) */
   "Server Debug Verbose Level (0-5) ",   /* Desc: (34 char max) */
   2,                                  /* data size */
   &svr_verbose,                       /* RAM location */
   NV_SVR_VERBOSE,                     /* NV Address */
   0,    255,                          /* allowable data min, max */
   1,                                  /* default data */
   NULL,                               /* Default value */
   UINT8_FMT,                          /* display format */
   NO_ACTION,                          /* Action on update */
   },

   {
   /* Socket Timeout (sec) */
   "SCK_TMOUT",                        /* variable name (15 char max) */
   "Socket Timeout (seconds) ",        /* Desc: (34 char max) */
   2,                                  /* data size */
   &svr_sck_tmout,                     /* RAM location */
   NV_SCK_TMOUT,                       /* NV Address */
   0,    600,                          /* allowable data min, max */
   1,                                  /* default data */
   NULL,                               /* Default value */
   UINT16_FMT,                         /* display format */
   NO_ACTION,                          /* Action on update */
   },

   {
   /* Time of Day Printout interval (sec) */
   "TOD_INTV",                         /* variable name (15 char max) */
   "Time of Day Printout (seconds) ",        /* Desc: (34 char max) */
   2,                                  /* data size */
   &tod_interval,                      /* RAM location */
   NV_TOD_INTV,                        /* NV Address */
   0,   (60*60*24),                    /* allowable data min, max */
   60,                                 /* default data */
   NULL,                               /* Default value */
   UINT16_FMT,                         /* display format */
   NO_ACTION,                          /* Action on update */
   },

   {
   /* GMT Offset (hours) */
   "GMT_OFFS",                         /* variable name (15 char max) */
   "GMT Time Zone Offset (hours) ",    /* Desc: (34 char max) */
   2,                                  /* data size */
   &gmt_offset,                        /* RAM location */
   NV_GMT_OFFSET,                      /* NV Address */
   -24,   24,                          /* allowable data min, max */
   -8,                                 /* default data */
   NULL,                               /* Default value */
   INT16_FMT,                          /* display format */
   NO_ACTION,                          /* Action on update */
   },

   {
   /* Show Timestamp*/
   "SHW_SPM",                          /* variable name (15 char max) */
   "Show Timestamp each log ",         /* Desc: (34 char max) */
   1,                                  /* data size */
   &shw_spm,                           /* RAM location */
   NV_SHW_SPM,                         /* NV Address */
   0,   1,                             /* allowable data min, max */
   0,                                  /* default data */
   NULL,                               /* Default value */
   UINT8_FMT,                          /* display format */
   NO_ACTION,                          /* Action on update */
   },

   {
   /* Watchdog Period (msec) */
   "WDOG_MS",                          /* variable name (15 char max) */
   "Watchdog Period (msec) ",          /* Desc: (34 char max) */
   2,                                  /* data size */
   &wdog_period,                       /* RAM location */
   NV_WDOG_MSEC,                       /* NV Address */
   0,   10000,                         /* allowable data min, max */
   100,                                /* default data */
   NULL,                               /* Default value */
   UINT16_FMT,                         /* display format */
   NO_ACTION,                          /* Action on update */
   },


   /*** IP BOOT Parameters ***/
   {
   /* DHCP Enable */
   "DHCP_ENB",                         /* variable name (15 char max) */
   "DHCP Enable ",                     /* Desc: (34 char max) */
   1,                                  /* data size */
   &nv_dhcp_enable,                    /* RAM location */
   NV_DHCP_ENB,                        /* NV Address */
   0,    1,                            /* allowable data min, max */
   0,                                  /* default data */
   NULL,                               /* Default value */
   UINT8_FMT,                          /* display format */
   REBOOT_ACTION,                      /* Action on update */
   },

   /* IP Address */
   {
   "IP_ADDR",                          /* variable name (15 char max) */
   "IP Address ",                      /* Desc: (34 char max) */
   4,                                  /* data size */
   &nv_static_ip,                      /* RAM location */
   NV_IP,                              /* NV Address */
   0,    0,                            /* allowable data min, max (internal units) */
   (192)+(168<<8)+(185<<16)+(3<<24),   /* default data (internal units) */
   NULL,                               /* Default value */
   IP_FMT,                             /* display format */
   REBOOT_ACTION,                      /* Action on update */
   },

   /* Gateway IP Address */
   {
   "GATEWAY",                          /* variable name (15 char max) */
   "Gateway IP Address ",              /* Desc: (34 char max) */
   4,                                  /* data size */
   &nv_gateway_ip,                     /* RAM location */
   NV_GATEWAY,                         /* NV Address */
   0,    0,                            /* allowable data min, max (internal units) */
   (192)+(168<<8)+(185<<16)+(1<<24),   /* default data (internal units) */
   NULL,                               /* Default value */
   IP_FMT,                             /* display format */
   REBOOT_ACTION,                      /* Action on update */
   },

   /* Subnet Mask */
   {
   "SUBNET_MASK",                      /* variable name (15 char max) */
   "Subnet Mask ",                     /* Desc: (34 char max) */
   4,                                  /* data size */
   &nv_subnetmask,                     /* RAM location */
   NV_SUBNET_MASK,                     /* NV Address */
   0,    0,                            /* allowable data min, max (internal units) */
   (255)+(255<<8)+(255<<16)+(0<<24),   /* default data (internal units) */
   NULL,                               /* Default value */
   IP_FMT,                             /* display format */
   REBOOT_ACTION,                      /* Action on update */
   },


   /* MAC Hardware Address */
   {
   "MAC_ADDR",                         /* variable name (15 char max) */
   "MAC Hardware Address ",            /* Desc: (34 char max) */
   6,                                  /* data size */
   &nv_emac_addr[0],                   /* RAM location */
   NV_MAC_ADDR,                        /* NV Address */
   0,    0,                            /* allowable data min, max (internal units) */
   0,                                  /* default data (internal units) */
   &nv_mac_def[0],                     /* Default value */
   MAC_FMT,                            /* display format */
   REBOOT_ACTION,                      /* Action on update */
   },

   {
   /* Unit Serial Number */
   "UNIT_SERNO",                       /* variable name (15 char max) */
   "Unit Serial Number ",              /* Desc: (34 char max) */
   2,                                  /* data size */
   &nv_serno,                          /* RAM location */
   NV_SERNO,                           /* NV Address */
   0,    0xFFFF,                       /* allowable data min, max */
   0,                                  /* default data */
   NULL,                               /* Default value */
   UINT16_FMT,                         /* display format */
   NO_ACTION,                          /* Action on update */
   },

   /* NV Default Version */
   {
   "NV_DEF_VER",                       /* variable name (15 char max) */
   "NV Default Version ",              /* Desc: (34 char max) */
   1,                                  /* data size */
   NULL,                               /* RAM location (don't copy) */
   NV_DEF_VER,                         /* NV Address */
   0,    0xFF,                         /* allowable data min, max */
   0,                                  /* default data (not used) */
   &nv_def_ver,                        /* Default value */
   SKIP_FMT,                           /* display format */
   NO_ACTION,                          /* Action on update */
   }

}

#endif
   ;

// total # of parameters...
_EXTRN_  const WORD NUM_CFG_DEF
   #ifdef NV_C
   = sizeof(cfg_param) /
     sizeof(cfg_param[0])
   #endif
   ;

_EXTRN_  const WORD  CFG_DEF_SIZE
  #ifdef NV_C
   = sizeof(cfg_param)
   #endif
   ;


/*** Function Prototypes ***/
void nv_init(void);
int nv_cfg_cmd(int argc, char *argv[]);
void nv_save(void);
void nv_cfg_init(void);
void nv_cfg_def_load(unsigned level);
void nv_cfg_enter(void);
long nv_fmt_val(char *buf,  /* string to print */
             void *val,  /* ptr to value to format */
             unsigned fmt,   /* fmt type */
             unsigned size);  /* number of bytes */
void nv_store_val(long val,
             void *ram_ptr,  /* ptr to RAM location */
             void *nv_ptr,   /* ptr to NV ram shadow array */
             unsigned size   /* number of bytes */
             );
long dot2ip(char *buf);
char *ip2dot(char *s, long ipaddr);
char * mac2str(char *buf, UINT8 mac_addr[6]);
void str2mac(char *buf, UINT8 MacArray[6]);
void nv_cfg_def_check(void);
void  nv_cfg_edit(void);

#undef  _EXTRN_

#endif /* NVCFG_H_ */


