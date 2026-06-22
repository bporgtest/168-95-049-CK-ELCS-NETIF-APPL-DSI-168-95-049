/*
|==============================================================================
|  NVCfg.C  - NonVolatile routines
|
|  Config Menu Routines.  These routines provide a mechanism for
|  non-volatile storage and control of configuration items.
|  They implement a non-volatile memory system using the internal
|  FLASH memory page within the Stellaris processor.
|
|  These routines support run time reading and writting of these locations,
|  as well as utility routines to load defaults, low level editor and
|  a high level interactive configuration manager.
|
|  This top most two pages of FLASH memory are used for this purpose.
|  Each is 1K for a total of 2K bytes of Flash.
|
|  The Stellaris DriverLib Utility routines from:
|     flash_pb.c and flash_pb.h
|  handle the low level storage and retrieval.
|
|  At run-time, all values are stored in a common array in local
|  memory called nv_config[].   This holds 256 bytes.   Parameters
|  can by any # of bytes long.   At wakeup all values are first
|  copied from FLASH into nv_config[].   Then individual parameters
|  are also copies to local RAM values with appropriate sizing.
|
|  The flash_pb routines store several copies of this array in Flash.
|  The most recently saved set is recalled at startup.   Each time
|  a change is made, a new set is stored to the next available
|  Flash block.  When necessary the flash blocks are erased before
|  storing.   A total of 2K / 256 = 8 copies are stored at one
|  time.   Note that since flash is erased in 1K blocks, there
|  will always be 4 previous copies of the data stored in flash.
|
|
|  Routines in this module:
|    NV_INIT()  -  Initialize NV system
|    NV_CMD()  -  NV Utility menu shell command
|    NV_CFG_ENTER()  -  interactive entry of CONFIG parameters
|    NV_FMT_VAL()  -  format value for printing according to format type
|    NV_STORE_VAL()  -  store value to RAM and nv_data[]
|    NV_CFG_INIT()  -  initialize CFG RAM parameters from NV RAM
|    NV_CFG_DEF_LOAD()  -  Load Defaults into NV RAM
|    MAC2STR - format MAC address into printable string
|    MASK2STR - format subnet MASK into printable string
|    SHW_BOOT_CFG -  show PDU Boot Config parameters
|==============================================================================
*/

#include <stdlib.h>
#include <string.h>
#include <ctype.h>
#include "inc/hw_ints.h"
#include "inc/hw_memmap.h"
#include "inc/hw_can.h"
#include "inc/hw_types.h"
#include "driverlib/can.h"
#include "driverlib/debug.h"
#include "driverlib/gpio.h"
#include "driverlib/interrupt.h"
#include "driverlib/sysctl.h"
#include "utils/uartstdio.h"
#include "utils/flash_pb.h"
#include "utils/ustdlib.h"

#include "utils/lwiplib.h"
#include "NetIF.h"
#include "CanTask.h"
#include "ConsoleTask.h"
#include "DevSvr.h"

#define  NV_C   /* Take ownership of NV globals */
#include "NVCfg.h"
#undef   NV_C



/*
|----------------------------------------------------------------
|   NV_INIT()  -  Initialize NV system
|
|   This routine must be called once at system startup to
|   initialize the NV parameters.   It will read the FLASH
|   memory and store the results in the global config[]
|   array.
|
|----------------------------------------------------------------
*/
void nv_init(void){

	unsigned char *PBPtr;

	// setup PB blocks
	FlashPBInit(NV_PB_START, NV_PB_START+NV_PB_TOTAL, NV_PB_SIZE);

	// Read newest block into nv_config[]
	PBPtr = FlashPBGet();
	memcpy(nv_config, PBPtr, NV_PB_SIZE);

    /* automatically load NV defaults if version # changes or there is a checksum error */
    if((nv_config[NV_DEF_VER] == 0xFF)  /* first time init! */
      || (nv_config[NV_DEF_VER] == 0x00))
        nv_cfg_def_load(2); /* full update */
    else if((nv_config[NV_DEF_VER] != nv_def_ver))  /* version update */
        nv_cfg_def_load(0);  /* normal  partial update */
    else
        /* copy specific values into RAM according to CFG[] structure */
        nv_cfg_init();

    log_printf("NVCFG Vers: %u", nv_config[NV_DEF_VER]);

}


/*
|----------------------------------------------------------------
|   NV_CFG_CMD()  -  NVCFG Command Handler
|
|   nvcfg                : interactive CFG menu
|   nvcfg edit           : interactive edit by address
|   nvcfg def            : load level <n> Defaults
|   nvcfg chk            : show non-default values
|----------------------------------------------------------------
*/
int nv_cfg_cmd(int argc, char *argv[])
{
	long ltemp;
    char sbuf[40];

	ltemp = 0;
    if(argc > 1){   // one or more parameter
        if(!(strcasecmp(argv[1], "edit"))){
      	    nv_cfg_edit();
        }
        else if(!(strcasecmp(argv[1], "def")) ){
        	if(argc > 2){
            	ltemp = strtol(argv[2], NULL, 0);
        	}
        	else {
        		console_printf("\nLoad NVCFG Defaults (0=App only, 1=also IP, 2=FULL)? ");
                con_gets(sbuf, SBUFLEN);
                if(sbuf[0] >= '0' && sbuf[0] <= '2')
                	ltemp = sbuf[0] - '0';
        	}
           	nv_cfg_def_load(ltemp);
        }
        else if(!(strcasecmp(argv[1], "chk")) ){
       	    nv_cfg_def_check();
        }
        else {
        	console_printf("nvcfg                              : Enter NVCFG by name\n");
        	console_printf("nvcfg edit                         : Edit by NVCFG addr\n");
        	console_printf("nvcfg def <0=App, 1=IP, 2=Full>    : load level <N> NVCFG defaults\n");
        	console_printf("nvcfg chk                          : check NVCFG defaults\n");
        	console_printf("nvcfg ?                            : show NVCFG help\n");
        }
    }
    else {
    	nv_cfg_enter();
    }


    //
    // Return success.
    //
    return(0);
}



/*
|----------------------------------------------------------------
|   NV_SAVE()  -  Save nv_data[] array into FLASH memory
|----------------------------------------------------------------
*/
void nv_save(void)
{
	wdog_clear();
	FlashPBSave(nv_config);
	console_printf("\nNV_Save Complete.");
}


/*
|--------------------------------------------------------------------
|  NV_CFG_INIT()  -  initialize CFG RAM parameters from NV RAM
|
|  This routine will initialize ram parameters from NV RAM, according
|  the the CFG control structure.   For each parameter in
|  the control structure, copy the values from nv_sdw[] array
|  into the designated RAM variable.
|
|--------------------------------------------------------------------
*/
void nv_cfg_init(void)
{

   unsigned i;

   /* Copy from nv_data[] array into various RAM locations */
   for(i=0; i<NUM_CFG_DEF; i++){
       if(cfg_param[i].ram_ptr != NULL){
           memcpy(cfg_param[i].ram_ptr, &nv_config[cfg_param[i].nv_addr], cfg_param[i].size);
       }
   }
}


/*
|--------------------------------------------------------------------
|  NV_CFG_DEF_LOAD()  -  Load Defaults into NV RAM
|
|  This routine will load default values into the NV FLASH locations
|  for each parameter defined in the cfg_parm[] control structure.
|  Note: Only those locations defined are updated.
|
|  Three levels of defaults can be loaded:
|    0 = load only application values locations: 0..NV_CFG_START-1
|         (excludes Ethernet config and SERNO)
|    1 = load all APP plus CONFIG locations: 0..NV_DEF_TOP-1
|         (excludes SERNO and MAC ADDR)
|    3 = FULL Load - all locations
|--------------------------------------------------------------------
*/
void nv_cfg_def_load(
    unsigned level      /* 0=normal (all except protected), 1=include CFG, 3=all locations */
    )
{

    unsigned i;
    void *def_ptr;
    unsigned  last_loc;
    unsigned  new_cnt;    /* # of values updated */

    console_printf("\nLoading NV CFG Defaults, level:%u (ver:%u)..", level, nv_def_ver);

    if(level == 0)
        last_loc = NV_CFG_START-1;  /* only APP values */
    else if(level == 1)
        last_loc = NV_DEF_TOP-1;   /* also Ethernet config */
    else{
        last_loc = NV_SIZE-1;  /* ALL */

        /* For FULL load, force all locations to zero first */
        // skip first two locations used for PB management
        for(i=2; i<NV_SIZE; i++)
            nv_config[i] = 0;
    }

    /* Copy defaults into NV shadow array */
    new_cnt = 0;
    for(i=0; i<NUM_CFG_DEF; i++){  /* don't update SERNO or checksums */

    	// Use Default value from either selected mem variable or from cfg_param[] array
        def_ptr = cfg_param[i].def_val_ptr;  /* use default value referenced by ptr */
        if(def_ptr == NULL)
            def_ptr = (void *)&cfg_param[i].def_data;  /* use default value directly from CFG[] struc */
        if(cfg_param[i].nv_addr <= last_loc){
            if(memcmp(&nv_config[cfg_param[i].nv_addr], def_ptr, cfg_param[i].size) != 0){
                memcpy(&nv_config[cfg_param[i].nv_addr], def_ptr, cfg_param[i].size);
                new_cnt++;
//                    console_printf("\ndef %u:  nv_addr:%u size:%u ", i, cfg_param[i].nv_addr, cfg_param[i].size);
            }
        }
    }

    /* Write NV Shadow array into Flash */
    nv_save();

    /* make sure all values are copied back into RAM locations */
    nv_cfg_init();

    console_printf("\nCFG_DEF_LOAD, %u values updated\n", new_cnt);
}

/*
|-------------------------------------------------------------------------
|  NV_CFG_ENTER()  -  interactive entry of CONFIG parameters
|
|  This routine prompts the user to view and optionally adjust
|  configuration parameter values.  Each parameter is displayed
|  as a text string followed by the value.   The user can
|  enter a new value or skip it and move to the next parameters.
|
|  These actions are supported:
|
|    <Enter> - advanced to next parameter.
|    <Bksp>  - backup to previous parameter.
|    <Esc>   - abort entry, exit menu
|    value<Enter> - store new value.  Value is limited to
|                   appropriate min/max range for the particular
|                   parameter.
|
|   0x(value)  - enter HEX value.
|
|
|--------------------------------------------------------------------------
*/
void nv_cfg_enter(void)
{
    long ltemp;
    long lval;
    int stat;
    unsigned i;
    unsigned fmt;
    unsigned size;
    long min_data;
    long max_data;
    unsigned update_flag;
    unsigned nv_addr;
    char sbuf[40];
    unsigned n;
    //unsigned int i1, i2, i3, i4, i5, i6;
    UINT8 *ram_ptr;
    UINT8 macaddr[6];

    update_flag = 0;
    console_printf("\n*** Enter System NVCFG Values ***");
    console_printf("\n*** <ESC><Enter> to quit, <^E><Enter> to backup ***\n");
    i = 0;
    while(i < NUM_CFG_DEF){
        nv_addr = cfg_param[i].nv_addr;
        fmt = cfg_param[i].disp_format;
        size = cfg_param[i].size;
        min_data = cfg_param[i].min_data;
        max_data = cfg_param[i].max_data;

        if(fmt == SKIP_FMT) {
            i++;
            continue;       /* skip this parameter */
        }

        /* Show Description */
        console_printf("%s", cfg_param[i].desc);
        /* pad with "." dots */
        for(n=strlen(cfg_param[i].desc); n<35; n++)
        	console_putc('.');

        /* format value to print according to format type */
        lval = nv_fmt_val(sbuf, cfg_param[i].ram_ptr, fmt, size);
        console_printf("%s", sbuf);  /* "...........[% 6d]: " */

        /* prompt for new value or action */
        con_gets(sbuf, SBUFLEN);
        if(sbuf[0] == ESC){
        	console_printf("\r<Esc>");
            break;
        }
        else if(sbuf[0] == '\b'){  /* backup one parameter */
            if(i > 0)
                i--;
            console_printf("\n");
        }
        else if (sbuf[0] != '\0'){   /* something entered? */
            stat = 0;
            if(fmt == STR_FMT){
                /* Note: cannot enter NULL string, since this means "no change" */
                if(sbuf[0] != '\0'){
                    stat = 1;
                    /* copy new value to RAM and also nv_data[] */
                    strcpy(cfg_param[i].ram_ptr, sbuf);
                    strcpy((char *)&nv_config[nv_addr], sbuf);
                }
            }
            else if(fmt == IP_FMT){
                /* Here IP values are entered in dot string format "192.168.2.12"
                 |  saved in RAM in DWORD (IPaddr) format:  0x0C02A8C0
                 |  saved in NVRAM in DWORD (IPaddr) format: 0x0C02A8C0
                 */
                if(sbuf[0] != '\0'){
                    ltemp = dot2ip(sbuf);
                    stat = 1;
//                    console_printf("([%s] %08X)\n", sbuf, ltemp);
                    /* copy new value to RAM and also nv_data[] */
                    *((UINT32 *)cfg_param[i].ram_ptr) = (UINT32)ltemp;
                    *((UINT32 *)&nv_config[nv_addr]) = (UINT32)ltemp;
                }
            }
            else if(fmt == MAC_FMT){
                if(sbuf[0] != '\0'){
					// format: "%x:%x:%x:%x:%x:%x"
					str2mac(sbuf, macaddr);   // str -> byte array
					ram_ptr = (UINT8 *)cfg_param[i].ram_ptr;
					for(n=0; n<6; n++){
						*ram_ptr++ = macaddr[n];
						*((UINT8 *)&nv_config[nv_addr++]) = macaddr[n];
					}
                    stat = 1;  // new value
                }
            }
            else {  /* assume numeric value */
                /* allow entry in any format */
				ltemp = strtol(sbuf, NULL, 0);
                if(ltemp != lval){  // Value changed?
                    if(fmt & UNSIGNED_FMT) {  /* unsigned */
                        if((UINT32)ltemp > (UINT32)max_data)
                           ltemp = max_data;
                        else if((UINT32)ltemp < (UINT32)min_data)
                           ltemp = min_data;
                    }
                    else{  /* signed */
                        if(ltemp > max_data){
                            ltemp = max_data;
                        }
                        else if(ltemp < min_data){
                            ltemp = min_data;
                        }
                    }
                    /* copy new value to RAM and also nv_data[] */
                    nv_store_val(ltemp, cfg_param[i].ram_ptr, &nv_config[nv_addr], size);
                }
                stat = 1;  // new value
            }
            if(stat != 0){   /* was something entered? */
                update_flag = 1;    /* reminder to update FLASH at end */
                switch(cfg_param[i].action){
                    case 0:   /* no action */
                    default:
                        break;

                    case 2:
                        break;

                }
            }  /* end if stat==1 */
        }
        else{  /* nothing entered - advance to next item */
            i++;
        }
    }

    // If any value was updated, then we need to also update
    // non-volatile array in FLASH.
    //
    if(update_flag){
        nv_save();
    }
    console_printf("\n");
}


/*
|-------------------------------------------------------------------------
|  NV_FMT_VAL()  -  format value for printing according to format type
|-------------------------------------------------------------------------
*/
long nv_fmt_val(char *buf,  /* string to print */
             void *val,  /* ptr to value to format */
             unsigned fmt,   /* fmt type */
             unsigned size)  /* number of bytes */
{
     int ltemp;
     char s[80];

    /* fetch data from RAM
     | Note: # of bytes does not necessarily match the display format size
     */

    ltemp = 0;
    if(fmt & UNSIGNED_FMT){
        if(size == 1)
            ltemp = *((UINT8 *)val);
        else if(size == 2)
            ltemp = *((UINT16 *)val);
        else if(size == 4)
            ltemp = *((UINT32 *)val);
        /* other sizes are handled uniquely below */
    }
    else{  /* unsigned */
        if(size == 1)
            ltemp = *((INT8 *)val);
        else if(size == 2)
            ltemp = *((INT16 *)val);
        else if(size == 4)
            ltemp = *((INT32 *)val);
    }

    switch (fmt){
        case INT8_FMT:
            ltemp = *((INT8 *)val);
            usprintf(buf, ".............[%4d]: ", ltemp);
            break;

        case UINT8_FMT:
            ltemp = *((UINT8 *)val);
            usprintf(buf, "..............[%3u]: ", ltemp);
            break;

        case INT16_FMT:
        	usprintf(buf, "...........[%6d]: ", ltemp);
            break;

        case UINT16_FMT:
        	usprintf(buf, "............[%5u]: ", ltemp);
            break;

        case INT32_FMT:
        	usprintf(buf, "......[%11d]: ", ltemp);
            break;

        case UINT32_FMT:
        	usprintf(buf, ".......[%10u]: ", ltemp);
            break;

        case HEX8_FMT:
        	usprintf(buf, "..............[%02Xh]: ", ltemp);
            break;

        case HEX16_FMT:
        	usprintf(buf, "............[%04Xh]: ", ltemp);
            break;

        case HEX32_FMT:
        	usprintf(buf, "........[%08Xh]: ", ltemp);
            break;

        case STR_FMT:
        	usprintf(buf, "..[%-15s]: ", (char *)val);
            break;

        case IP_FMT:
            /* IP address stored in RAM as DWORD (IPaddr format) */
            ip2dot(s, ltemp);  /* convert from 4-byte IP value to string "192.168.2.34" */
            usprintf(buf, "..[%15s]: ", s);
            break;

        case MAC_FMT:
            /* Mac addr is 6 BYTE array */
        	usprintf(buf, "[%17s]: ", mac2str(s, (UINT8 *)val));
            break;

        default:
        	usprintf(buf, "********");  /* unknown format */
            break;
    }
    // for numeric values - return starting value (others return 0)
    return (ltemp);
}


/*
|-------------------------------------------------------------------------
|  NV_STORE_VAL()  -  store value to RAM and nv_data[]
|-------------------------------------------------------------------------
*/
void nv_store_val(long val,
             void *ram_ptr,  /* ptr to RAM location */
             void *nv_ptr,   /* ptr to NV ram shadow array */
             unsigned size   /* number of bytes */
             )
{

    if(size == 1){
        *((INT8 *)ram_ptr) = (INT8)val;
        *((INT8 *)nv_ptr) = (INT8)val;
    }
    else if(size == 2){
        *((INT16 *)ram_ptr) = (INT16)val;
        *((INT16 *)nv_ptr) = (INT16)val;
    }
    else if(size == 4){
        *((INT32 *)ram_ptr) = (INT32)val;
        *((INT32 *)nv_ptr) = (INT32)val;
    }

}


/*
|-------------------------------------------------------------------------
|  DOT2IP() - convert character string of the form: 192.168.2.123
|             into a long integer.
|
|  Numbers are stored in BIG ENDIAN format (IP compatible)
|
|     "192.168.2.123"
|       |   |  |  +------ lval & 0xFF000000  MSB
|       |   |  +--------- lval & 0x00FF0000  LSB+2
|       |   +------------ lval & 0x0000FF00  LSB+1
|       +---------------- lval & 0x000000FF  LSB
|-------------------------------------------------------------------------
*/
long dot2ip(char *buf)
{
    char *sp;
    UINT8 val[4];  // hold 4 sub vals
    unsigned n;

    val[0] = 0;
    val[1] = 0;
    val[2] = 0;
    val[3] = 0;

    sp = buf;
    n = 0;

    // skip leading white space
    while(isspace((int)*buf))
    	buf++;
    while(n < 4){  // convert 4 values
    	if (isdigit((int)*buf)){
    		buf++;
    	}
    	else {
        	*buf = 0;  // terminate sub string
        	val[n] = strtol(sp, NULL, 0);
        	n++;
        	buf++;
        	sp = buf;  // start of next substring
        	if(*buf == 0)
        		break; // stop on EOS
        }
    }

    return(*(long *)val);
}

/*
|--------------------------------------------------------------------
|  IP2DOT() - convert from 4-byte IP value to string "192.168.185.3"
|
|  LITTLE ENDIAN format
|--------------------------------------------------------------------
*/
char *ip2dot(char *s, long ipaddr)
{
	UINT8 *pucTemp = (UINT8 *)&ipaddr;

    pucTemp = (unsigned char *)&ipaddr;
    //
    // Convert the IP Address into a string.
    //
    usprintf(s, "%d.%d.%d.%d", pucTemp[0], pucTemp[1], pucTemp[2],
             pucTemp[3]);

    return(s);
}

/*
|--------------------------------------------------------------------
|  MAC2STR - format MAC address into printable string
|--------------------------------------------------------------------
*/
char * mac2str(char *buf, UINT8 mac_addr[6]){
    usprintf(buf, "%02X:%02X:%02X:%02X:%02X:%02X",
        mac_addr[0], mac_addr[1], mac_addr[2],
        mac_addr[3], mac_addr[4], mac_addr[5]);
    return(buf);
}

/*
|-------------------------------------------------------------------------
|  str2mac() - convert character string of the form: AA:BB:CC:DD:EE:FF
|  Into BYTE array values.
|-------------------------------------------------------------------------
*/
void str2mac(char *buf, UINT8 val[6])
{
    char *sp;
    unsigned n;

    for(n=0; n<6; n++)
    	val[n] = 0;

    sp = buf;
    n = 0;

    // skip leading white space
    while(isspace((int)*buf))
    	buf++;
    while(n < 6){  // convert 6 values
    	if (isxdigit((int)*buf)){
    		buf++;
    	}
    	else {
        	*buf = 0;  // terminate sub string
        	val[n] = strtol(sp, NULL, 16);
//        	console_printf(">>n:%u s[%s] val:%X\n", n, sp, val[n]);
        	n++;
        	buf++;
        	sp = buf;  // start of next substring
        	if(*buf == 0)
        		break; // stop on EOS
        }
    }
}


/*
|--------------------------------------------------------------------
|  NV_CFG_DEF_CHECK() - show values which differ from DEFAULT
|--------------------------------------------------------------------
*/
void nv_cfg_def_check(void)
{
	unsigned wtemp;
	unsigned i;
    BYTE *def_ptr;
    BYTE *mem_ptr;
    unsigned stat;
//    unsigned ip;
    unsigned n;


    console_printf("\nValues which differ from default...");

    wtemp = 0;
    for(i=0; i<NUM_CFG_DEF; i++){
       def_ptr = cfg_param[i].def_val_ptr;  /* use default value referenced by ptr */
       if(def_ptr == NULL)
            def_ptr = (void *)&cfg_param[i].def_data;  /* use default value directly from CFG[] struc */
#if 0
       if(cfg_param[i].disp_format == IP_DOT_FMT){
           /* Convert dot type string into DWORD ip addr */
           ip = dot2ip(def_ptr);
           def_ptr = &ip;  /* now compare against this value */
       }
#endif
       mem_ptr = &nv_config[cfg_param[i].nv_addr];
       stat = memcmp(mem_ptr, def_ptr, cfg_param[i].size);
       if(stat != 0){
           wtemp++;
           console_printf("\nNV_Addr:%3d size:%u ", cfg_param[i].nv_addr, cfg_param[i].size);
           if(cfg_param[i].size == 1)
        	   console_printf("%02X def:%02X",  *((UINT8 *)mem_ptr), *((UINT8 *)def_ptr));
           else if(cfg_param[i].size == 2)
        	   console_printf("%04X def:%04X",  *((UINT16 *)mem_ptr), *((UINT16 *)def_ptr));
           else if(cfg_param[i].size == 4)
        	   console_printf("%08X def:%08X",  *((UINT32 *)mem_ptr), *((UINT32 *)def_ptr));
           else if(cfg_param[i].size == 6){
        	   for(n=0;n<6;n++)
        		   console_printf("%02X.",  *mem_ptr++);
        	   console_printf(" def:");
        	   for(n=0;n<6;n++)
        		   console_printf("%02X.",  *def_ptr++);
           }

       }
   }
   console_printf("\n %u values differ.", wtemp);
}

/*
|--------------------------------------------------------------------
|  NV_CFG_EDIT() - interactive edit of NVCFG by address
|--------------------------------------------------------------------
*/

void  nv_cfg_edit(void)
{
	char c;
	unsigned short addr;
    int itemp;
    short val;
    int update_flag;
    char sbuf[40];


	addr = 0;
	val = 0;
	update_flag = 0;
	while(1){
		console_printf("\nEnter NVCFG addr [0..%u]: ", NV_SIZE-1);
		itemp = addr;
		if(get_int(&itemp)==0)
		   break;   // abort on ESC
		addr = itemp;
		if(addr > NV_SIZE)
			addr = NV_SIZE-1;
		while(1){
            itemp = nv_config[addr];
            console_printf("NVCFG addr:%3u data:%4d [%02Xh] ",
				addr, itemp, itemp);

			con_gets(sbuf, SBUFLEN);
			c = sbuf[0];
			if(c == ESC){  /* abort entry */
				break;
			}
			else if(c == '\b'){
			   if(addr != 0)
				   addr--;
			   else
				   addr = NV_SIZE-1;
			   console_printf("\n");
			}
			else if(c == 0){   /* '\n' */
			   addr++;
			   if(addr > NV_SIZE-1)
				   addr = 0;
			}
			else{
				/* allow entry in any format */
//				stat = sscanf(sbuf, "%i", &itemp);
				val = strtol(sbuf, NULL, 0);
				if(itemp != val){
                    nv_config[addr] = (UINT8)itemp;
                    update_flag = 1;
				}
			}
		}
	}
    if(update_flag){
        nv_save();
    }

    console_printf("\n");

}

/* end NVCfg.c */



