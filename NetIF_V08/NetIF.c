//*****************************************************************************
//
// NetIF.c - ELCC Network Interface
//
//
// This is the "main" application running on the LM3S8962 MCU on the
// ELCC Board (168-96-054).  It's job is to interface the ELCC system
// to the Ethernet and communicate with the remote TDS computer.
//
//  Parts of this application are based on example codes supplied by
//  Luminary Micro (TI), including their StellarisWare DriverLib and the
//  LWIP protocol stack.
//
//  Routines in this file:
//     DisplayIPAddress() - Display an lwIP type IP Address.
//     UPDATE_IP_STATUS() - display IP if changed
//     lwIPHostTimerHanlder() - handle lwIP Timer
//     SysTickIntHanlder() -  10msec Timer Interrupt Service Routine
//     main() - main initialization and loop
//     set_tds_link() - Set new TDS LINK state
//     rst_cmd() - RST command handler
//     DO_RESET() - execute Software Reset
//     DELAY() -  delay 10msec x N
//     SHOW_NC_VERS()  - print program version string on debug port
//     void show_nc_serno(void)
//     GET_NC_BOOT_VERS() - get BOOT Version
//     SHOW_NC_BOOT_VERS() - print BOOT Version
//     ver_cmd() - VER command handler
//     elcc_update() - handle misc. ELCC update tasks
//     void set_nc_state()
//     SHW_EC_VER() - show EC Version
//     SHW_EC_BOOT_VER() - show EC Boot Version
//     SHW_FP_VER() - show FP Version
//     SHW_FP_BOOT_VER() - show FP Boot Version
//     SHW_VER() - show Version
//     SHW_TIME_OF_DAY() - print Time of Day
//     WDOG_INIT() - initialize Watchdog Timer
//     WDOG_CLEAR() - strobe watchdog timer
//     SHOW_RESET_CAUSE() - print cause of MCU Reset
//
//
//*****************************************************************************

#include "inc/hw_ints.h"
#include "inc/hw_memmap.h"
#include "inc/hw_nvic.h"
#include "inc/hw_types.h"
#include "inc/hw_uart.h"
#include "inc/hw_ethernet.h"
#include "driverlib/ethernet.h"
#include "driverlib/flash.h"
#include "driverlib/gpio.h"
#include "driverlib/interrupt.h"
#include "driverlib/sysctl.h"
#include "driverlib/systick.h"
#include "driverlib/udma.h"
#include "driverlib/watchdog.h"
#include "utils/locator.h"
#include "utils/lwiplib.h"
#include "utils/cmdline.h"
#include "utils/uartstdio.h"
#include "utils/ustdlib.h"
#include "httpserver_raw/httpd.h"

#define MAIN_C
#include "NetIF.h"
#undef MAIN_C

#include "Dib.h"
#include "DevSvr.h"
#include "CanTask.h"
#include "ConsoleTask.h"
#include "NVCfg.h"

//*****************************************************************************
//
//
//*****************************************************************************

volatile unsigned long gul_TickFlag;
long g_show_ip_stat = 0;   // 1= time to update IP status on LCD
unsigned short rotsw = 99;


//*****************************************************************************
//
// Defines for setting up the system clock.
//
//*****************************************************************************
#define SYSTICKHZ               100
#define SYSTICKMS               (1000 / SYSTICKHZ)
#define SYSTICKUS               (1000000 / SYSTICKHZ)
#define SYSTICKNS               (1000000000 / SYSTICKHZ)

//*****************************************************************************
//
// Interrupt priority definitions.  The top 3 bits of these values are
// significant with lower values indicating higher priority interrupts.
//
//*****************************************************************************
#define SYSTICK_INT_PRIORITY    0x80
#define ETHERNET_INT_PRIORITY   0xC0

//*****************************************************************************
//
// External Application references.
//
//*****************************************************************************
extern void fs_init(void);
extern void fs_tick(unsigned long ulTickMS);
extern unsigned short EC1_ok;         // Rx OK flag
extern unsigned long g_ulLinkFlag;  // PHY Link status (1=Connected)
extern unsigned long g_ulPHYStat;   // PHY MR1 status

extern tSvrData g_SvrData;   // Hold data here..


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

//******************************************************************************
//
// The DMA control structure table.
//
//******************************************************************************
#ifdef ewarm
#pragma data_alignment=1024
tDMAControlTable sDMAControlTable[64];
#pragma data_alignment=4
#else
tDMAControlTable sDMAControlTable[64] __attribute__ ((aligned(1024)));
#endif

//*****************************************************************************
//
// DisplayIPAddress() - Display an lwIP type IP Address.
//
//*****************************************************************************
void
DisplayIPAddress(unsigned long ipaddr)
{
    char pucBuf[16];
#if 0
    unsigned char *pucTemp = (unsigned char *)&ipaddr;

    //
    // Convert the IP Address into a string.
    //
    usprintf(pucBuf, "%d.%d.%d.%d", pucTemp[0], pucTemp[1], pucTemp[2],
             pucTemp[3]);

    console_printf("%s", pucBuf);
#else
    console_printf("%s", ip2dot(pucBuf, ipaddr));
#endif
}

//*****************************************************************************
//  UPDATE_IP_STATUS() - display IP if changed
//
//  This routine is called periodically from the main to check for IP
//  status updates and display on them the console.
//
//  Note: this logic previously was in the LWTIMER thread, but this
//        conflicted with using the LCD from the main thread..
//
//*****************************************************************************
void update_ip_status(void){

    static unsigned long ulLastIPAddress = 0;
    unsigned long ulIPAddress;

    ulIPAddress = lwIPLocalIPAddrGet();


    //
    // Check if IP address has changed, and display if it has.
    //
    if(ulLastIPAddress != ulIPAddress)
    {
        ulLastIPAddress = ulIPAddress;

        log_printf("IP:   ");
        DisplayIPAddress(ulIPAddress);
        log_printf("MASK: ");
        ulIPAddress = lwIPLocalNetMaskGet();
        DisplayIPAddress(ulIPAddress);
        log_printf("GW:   ");
        ulIPAddress = lwIPLocalGWAddrGet();
        DisplayIPAddress(ulIPAddress);
    }
}


//*****************************************************************************
//
// lwIPHostTimerHanlder() - handle lwIP Timer
//
// Required by lwIP library to support any host-related timer functions.
//
// This routine is called every 10ms from the lwIP tread to allow
// applications to update any timeout related tasks.
//*****************************************************************************
void
lwIPHostTimerHandler(void)
{

    g_show_ip_stat = 1;
    //
    // Handle Server Updates
    //
    SvrHandler();

}

//*****************************************************************************
//
// SysTickIntHanlder() -  10msec Timer Interrupt Service Routine
//
// The interrupt handler for the SysTick interrupt.
//
// This routine is called every 10msec from SysTick interrupt.
//
//*****************************************************************************
void
SysTickIntHandler(void)
{
//    static int led_tick = 0;

    // Blip PB0 high
    GPIOPinWrite(GPIO_PORTB_BASE, GPIO_PIN_0, GPIO_PIN_0);

    //
    // Call the lwIP timer handler.
    //
    lwIPTimer(SYSTICKMS);

    //
    // Run the file system tick handler.
    //
//    fs_tick(SYSTICKMS);


    // Set Tick Flag
    gul_TickFlag = 1;

    timer++;

    // Every 1.0 second, increment Time of Day
    elcc_msec += 10;
    if(elcc_msec >= 1000){
    	elcc_msec = 0;
        elcc_time++;   // add one second to Time of Day
    }

    GPIOPinWrite(GPIO_PORTB_BASE, GPIO_PIN_0, 0);
}


//*****************************************************************************
//
//  main() - main initialization and loop
//
//*****************************************************************************

int
main(void)
{
//    unsigned long ulUser0, ulUser1;
//    unsigned char pucMACArray[8];
    unsigned short new_sw;
    unsigned short old_sw;
    unsigned short db_cnt = 0;
    unsigned short led_cnt;
    unsigned short st1_led;
    unsigned long old_link = 99;
    unsigned short tod_cnt;
    unsigned short sec_cnt;
    tSvrState old_SvrState;

    //
    // Set the clocking to run directly from the PLL at 50MHz.
    //
    SysCtlClockSet(SYSCTL_SYSDIV_4 | SYSCTL_USE_PLL | SYSCTL_OSC_MAIN |
                   SYSCTL_XTAL_8MHZ);


    // Set current time of day = Jan 1, 2010
    // Hopefully TDS will reset our clock on wakeup..
    elcc_time = (2010-1970) * (60*60*24*365)   // seconds per year
    		+ (((2010-1968)/4)*60*60*24);          // leap year days

    //
    // Initialize the UART for debug output.
    //
    console_init();


    // Show Version Message as early in bootup as possible.
    // Note: Interrupts may not enabled at this time, however
    //       messages get queued in buffer and print later once
    //       interrupts are enabled.

    console_newline();
    show_nc_vers();

    // restore NVCFG values
    nv_init();

    // now SERNO is known in NV
    log_printf("NC Unit");   // prefix for SERNO
    show_nc_serno();

    get_nc_boot_vers();
    log_newline();
    show_nc_boot_vers();

    reset_cause = SysCtlResetCauseGet();
    show_reset_cause(reset_cause);
    SysCtlResetCauseClear(SYSCTL_CAUSE_LDO | SYSCTL_CAUSE_SW | SYSCTL_CAUSE_WDOG | SYSCTL_CAUSE_BOR | SYSCTL_CAUSE_POR | SYSCTL_CAUSE_EXT);

    //
    // Enable and Reset the Ethernet Controller.
    //
    SysCtlPeripheralEnable(SYSCTL_PERIPH_ETH);
    SysCtlPeripheralReset(SYSCTL_PERIPH_ETH);


    //
    // Enable Port F for Ethernet LEDs.
    //  Ethernet LED0  Bit PF3   Output
    //  Ethernet LED1  Bit PF2   Output
    //
    SysCtlPeripheralEnable(SYSCTL_PERIPH_GPIOF);
    GPIOPinTypeEthernetLED(GPIO_PORTF_BASE, GPIO_PIN_2 | GPIO_PIN_3);

    //   PE0 = ST1_LED
    //   PE1 = ST2_LED
    SysCtlPeripheralEnable(SYSCTL_PERIPH_GPIOE);
    GPIOPinTypeGPIOOutput(GPIO_PORTE_BASE, GPIO_PIN_0+GPIO_PIN_1);
    GPIOPinWrite(GPIO_PORTE_BASE, GPIO_PIN_0, GPIO_PIN_0);  // high = Off
    GPIOPinWrite(GPIO_PORTE_BASE, GPIO_PIN_1, GPIO_PIN_1);  // high = Off

    //   PD4-PD7 = ROTSW
    SysCtlPeripheralEnable(SYSCTL_PERIPH_GPIOD);
    GPIOPinTypeGPIOInput(GPIO_PORTD_BASE, GPIO_PIN_4+GPIO_PIN_5+GPIO_PIN_6+GPIO_PIN_7);
    GPIOPadConfigSet(GPIO_PORTD_BASE,
                     GPIO_PIN_4 | GPIO_PIN_5 | GPIO_PIN_6 | GPIO_PIN_7,
                     GPIO_STRENGTH_2MA, GPIO_PIN_TYPE_STD_WPU);  // enable pullups

    new_sw = GPIOPinRead(GPIO_PORTD_BASE, GPIO_PIN_4+GPIO_PIN_5+GPIO_PIN_6+GPIO_PIN_7);
    rotsw = (~new_sw >> 4) & 0x0F;
    log_printf("Rotsw: %X", rotsw);

    //
    // Configure the PB0, PB1, PB2, PB3, PB4, PB5 and PB6 to be outputs for Blips
    //
    SysCtlPeripheralEnable(SYSCTL_PERIPH_GPIOB);
    GPIOPinTypeGPIOOutput(GPIO_PORTB_BASE,
                          GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_2 | GPIO_PIN_3 | GPIO_PIN_4 | GPIO_PIN_5 | GPIO_PIN_6);
    GPIOPinWrite(GPIO_PORTB_BASE, GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_2 | GPIO_PIN_3 | GPIO_PIN_4 | GPIO_PIN_5 | GPIO_PIN_5, 0);

    //
    // Configure SysTick for a periodic interrupt.
    //
    SysTickPeriodSet(SysCtlClockGet() / SYSTICKHZ);
    SysTickEnable();
    SysTickIntEnable();

    //
    // Enable processor interrupts.
    //
    IntMasterEnable();

//     fs_init();

	shw_time_of_day();



    //
    // Configure the hardware MAC address for Ethernet Controller filtering of
    // incoming packets.
    //
    log_printf("MAC Address: %s", mac2str(sbuf, nv_emac_addr));

    //
    // Initialize the lwIP library, based on NVCFG values
    //
    lwIPInit(nv_emac_addr,    // MAC Addr
            nv_static_ip,     // IP Addr
            nv_subnetmask,    // Net Mask
            nv_gateway_ip,    // GW IP
            nv_dhcp_enable);  // IPADDR_USE_STATIC (0), IPADDR_USE_DHCP (1), IPADDR_USE_AUTOIP (2)

    //
    // Setup the device locator service.
    //
    //* LocatorInit();
    //* LocatorMACAddrSet(pucMACArray);
    //* LocatorAppTitleSet("EK-LM3S8962 enet_lwip");

    //
    // Indicate that DHCP has started.
    //
    if(nv_dhcp_enable)
        log_printf("Waiting for DHCP to set IP..");

    //
    // Initialize a sample httpd server.
    //
//    httpd_init();

    //
    // Set the interrupt priorities.  We set the SysTick interrupt to a higher
    // priority than the Ethernet interrupt to ensure that the file system
    // tick is processed if SysTick occurs while the Ethernet handler is being
    // processed.  This is very likely since all the TCP/IP and HTTP work is
    // done in the context of the Ethernet interrupt.
    //
    IntPriorityGroupingSet(4);
    IntPrioritySet(INT_ETH, ETHERNET_INT_PRIORITY);
    IntPrioritySet(FAULT_SYSTICK, SYSTICK_INT_PRIORITY);


    log_printf("SysClock:%u", SysCtlClockGet());

    Svr_Init();

    // Initialize CAN handler task
    can_task_init();


    nc_state = 99;   // force update
    set_nc_state(NC_IDLE_ST);


    wdog_init();  // start watchdog timer

    log_printf("*** Type \'help\' for help. ***\n");

    //
    // Loop forever.  All the work is done in interrupt handlers.
    //

    while(1)
    {
    	// We need to get back here..
    	wdog_clear();  // strobe watchdog timer

    	// check if we have any TCP data to process
    	SvrUpdate();  // process any RX data

        // Each 10msec tick - handle TSL update task
        if(gul_TickFlag){
            gul_TickFlag = 0;

            // Every 1.0 Seconds - optionally show Time of Day
            if(++sec_cnt >= 100){
            	sec_cnt = 0;
        		if((tod_interval != 0)   // 0 = disable printout
            	  && (++tod_cnt >= tod_interval)){   // NVCFG parameter
            		tod_cnt = 0;
            		if(svr_verbose >= 1){
            			shw_time_of_day();
            		}
            	}
            }


            // Handle CAN RX and TX messages
            can_task_update();


            if(g_show_ip_stat){
                g_show_ip_stat = 0;
                update_ip_status();
            }

            // Blink LED every 500ms
            if(++led_cnt > 50){
                led_cnt = 0;
                if(st1_led)
                    st1_led = 0;
                else
                    st1_led = GPIO_PIN_0;
                GPIOPinWrite(GPIO_PORTE_BASE, GPIO_PIN_0, st1_led);
            }

            // Read and Debounce RotSw
            new_sw = GPIOPinRead(GPIO_PORTD_BASE, GPIO_PIN_4+GPIO_PIN_5+GPIO_PIN_6+GPIO_PIN_7);
            new_sw = (~new_sw >> 4) & 0x0F;
            if(new_sw != old_sw){
                db_cnt = 5;
                old_sw = new_sw;
            }
            else if(db_cnt > 0){
                db_cnt--;
            }
            else {
                if(rotsw != new_sw){
                    rotsw = new_sw;
                    log_printf("Rotsw: %X", rotsw);
                    if((rotsw == 5) || (rotsw == 6))
                    	elcc_console_mode = 1;
                    else
                    	elcc_console_mode = 0;

                }
            }

            // process console commands
            console_update();


            // ELCC Task
            elcc_update();

            // Track Link State
            //   0: No Network (unplugged)
            //   1: Listen - no remote connection
            //   2: Connected - remote connection OK
            //   3: Fault - (not used)
            if(g_ulLinkFlag != old_link){
                old_link = g_ulLinkFlag;
                log_printf("Ethernet Link: %d", g_ulLinkFlag);
                if(g_ulLinkFlag){
                    if(g_ulPHYStat & PHY_MR1_100X_F)
                        console_printf(" 100Mb Full Duplex");
                    else if(g_ulPHYStat & PHY_MR1_100X_H)
                        console_printf(" 100Mb Half Duplex");
                    else if(g_ulPHYStat & PHY_MR1_10T_F)
                    	console_printf(" 10Mb Full Duplex");
                    else if(g_ulPHYStat & PHY_MR1_10T_H)
                    	console_printf(" 10Mb Half Duplex");

                    set_tds_link(TDS_LINK_LISTEN);
                }
                else {
                    set_tds_link(TDS_LINK_NONE);
                }
            }

            // Server State
            if(g_SvrData.eSvrState != old_SvrState){
                old_SvrState = g_SvrData.eSvrState;
                if(g_ulLinkFlag){
                    if(g_SvrData.eSvrState == STATE_SVR_CONNECTED)
                        set_tds_link(TDS_LINK_CONN);
                    else
                        set_tds_link(TDS_LINK_LISTEN);
                }
                else {
                    set_tds_link(TDS_LINK_NONE);
                }
                old_SvrState = g_SvrData.eSvrState;
            }

        }
    }
}
//--------------------------------------------------
//   set_tds_link() - Set new TDS LINK state
//--------------------------------------------------
void set_tds_link(BYTE new_link)
{
    if(new_link != tds_link){
        tds_link = new_link;
        log_printf("TDS Link: %d - ", tds_link);
        if(tds_link == TDS_LINK_NONE)
        	console_printf("NONE");
        else if(tds_link == TDS_LINK_LISTEN)
        	console_printf("LISTEN");
        else if(tds_link == TDS_LINK_CONN)
        	console_printf("CONNECTED");
        else if(tds_link == TDS_LINK_FAULT)
        	console_printf("FAULT");

        // If we lost our connection - make sure SW Lock is ON
        if(tds_link != TDS_LINK_CONN){
            if(ec1_stat.tds_lock == TDSLOCK_OFF)
                can_send_act(ACT_SW_LOCK, 0, 1, 0, 0);  // LOCK_ON

            // clear any pending cmds
            TdsCmd.cmd = 0;
            TdsCmd.rsp = 0;

        }
    }
}

//*****************************************************************************
//
// rst_cmd() - RST command handler
//
// rst          : execute Software Reset
// rst boot     : exit to Boot Loader
// rst wdog     : test watchdog
// rst ?        : show help
//*****************************************************************************
int rst_cmd(int argc, char *argv[])
{
    int shw_help = 0;
    char c;

    if(argc > 1){   // one or more parameter
        if(!(strcasecmp(argv[1], "boot"))){
        	console_printf("OK to Exit to Boot Loader (Y/N)?");
            c = console_getc();
            if((c == 'Y')||(c== 'y')){
                do_reset(1);
            }
        }
        else if(!(strcasecmp(argv[1], "wdog"))){
        	console_printf("Forcing Watchdog Reset...");
        	wdog_clear();  // restart timer to get clean timing.
        	while(1){
        		if(UARTRxBytesAvail()){
        			c = UARTgetc();
        			if (c == ESC){
        				console_printf("\n<Esc>\n");
        				break;   // abort
        			}
        		}
        	};   // no watchdog strobe
        }
        else {  // show help
            shw_help = 1;
        }
    }
    else {
    	console_printf("OK to Software RESET (Y/N)?");
        c = console_getc();
        if((c == 'Y')||(c== 'y')){
            do_reset(0);
        }
    }

    if(shw_help){
    	console_printf("rst         : execute Software Reset\n");
    	console_printf("rst boot    : exit to Boot Loader\n");
    	console_printf("rst wdog    : force watchdog reset\n");
    	console_printf("rst ?       : show RST help\n");
    }

    //
    // Return success.
    //
    return(0);
}

/*
 |----------------------------------------------------------
 |  DO_RESET() - execute Software Reset
 |
 |  Pass:  0 = Software Reset
 |         1 = Exit to Bootloader
 |----------------------------------------------------------
 */
void do_reset(unsigned sel)
{
    void (*boot)(void);    // ptr to a function with void parameters, returning void
    unsigned reset_addr;

    #define BOOT_BASE  0x00000000


    WatchdogResetDisable(WATCHDOG0_BASE);   // disable watchdog

    if(sel){
        log_printf("Exiting to Bootloader...");
        // fetch starting address from reset vector
        wait_tx();    /* wait for all messages to be sent */
        reset_addr = *(unsigned *)(BOOT_BASE+4);
        boot = (void(*)(void))reset_addr;    /* Where to jump..  */
        // console_printf(" rst:%06X", reset_addr);

        wait_tx();    /* wait for all messages to be sent */

        // Disable all the interrupts used by this app
        IntMasterDisable();  // disable interrupts

        // make sure all interrupt sources are disabled
        HWREG(NVIC_SYS_HND_CTRL) = 0;
        SysTickIntDisable();
        IntDisable(INT_UART0);
        IntDisable(INT_ETH);
        IntDisable(INT_CAN0);


        // Set HVIC to interrupt table in Application Flash
        HWREG(NVIC_VTABLE) = BOOT_BASE;

        // Set magic value in UART reg to force bootloader to stop
        HWREG(UART0_BASE + UART_O_ILPR) = 0x99;  // Magic Value

        GPIOPinWrite(GPIO_PORTE_BASE, GPIO_PIN_1, 0);  // ST2_LED ON
        GPIOPinWrite(GPIO_PORTE_BASE, GPIO_PIN_1, GPIO_PIN_1);  // ST2_LED OFF
        GPIOPinWrite(GPIO_PORTE_BASE, GPIO_PIN_1, 0);  // ST2_LED ON

        boot();             /* see ya!!! */
    }
    else {
        log_printf("Executing Software Reset...");
        wait_tx();    /* wait for all messages to be sent */
        IntMasterDisable();  // disable interrupts (just to be sure?)
        // HWREG(NVIC_VTABLE) = BOOT_BASE;

        SysCtlReset();  // full software reset (resets all registers)
    }

}

/*
|---------------------------------------
|   DELAY() -  delay 10msec x N
|---------------------------------------
*/
void delay(int dly)
{
    int stime, time;

    stime = timer;
    while(1){
        time = timer;  /* increments each 10msec */
        if(time - stime > dly)
            break;
    }
}



/*
|-------------------------------------------------------------------------
|   SHOW_NC_VERS()  - print program version string on debug port
|--------------------------------------------------------------------------
*/
void show_nc_vers(void)
{
    /* Show version string in format of
     |   "Version Name, 1.23 3/15/02 - Mar 15 08:19:50 2002"
     |   where Version Name and version #'s are defined
     |   in project.h file.
     */
    console_printf("%s, Vers %d.%02d - %d/%02d/%02d",
        Version_Name,
        Version_Major,
        Version_Minor,
        Version_Month,
        Version_Day,
        Version_Year);
    console_printf(" (%s %s)",
        __TIME__,
        __DATE__);
}

void show_nc_serno(void)
{
    console_printf(" Serno:%u", nv_serno);
}

/*
|-------------------------------------------------------------------------
|   GET_NC_BOOT_VERS() - get BOOT Version
|
|   Retrieve BootLoader version from Flash memory,
|   located in top 8 bytes of boot loader flash.
|
|       BOOT_VERS+0:  Version_CFG (0-255)
|       BOOT_VERS+1:  Version_Day (1-31)
|       BOOT_VERS+2:  Version_Month (1-12)
|       BOOT_VERS+3:  Version_Year (0-99)
|       BOOT_VERS+4:  Version_Minor
|       BOOT_VERS+5:  Version_Major
|       BOOT_VERS+6:  Checksum Low Byte
|       BOOT_VERS+7:  Checksum High Byte
|--------------------------------------------------------------------------
*/
void get_nc_boot_vers(void)
{
    BYTE *cp;                  // pointer to FLASH

    cp = (BYTE *) BOOT_VERS_ADDR;
    boot_vers.cfg = *(cp+0);
    boot_vers.day = *(cp+1);
    boot_vers.month = *(cp+2);
    boot_vers.year = *(cp+3);
    boot_vers.minor = *(cp+4);
    boot_vers.major = *(cp+5);
}


/*
|-------------------------------------------------------------------------
|   SHOW_NC_BOOT_VERS() - print BOOT Version
|--------------------------------------------------------------------------
*/
void show_nc_boot_vers(void)
{

    console_printf("NC BootLoader, Vers %d.%02d - %d/%02d/%02d cfg:%d",
        boot_vers.major,
        boot_vers.minor,
        boot_vers.month,
        boot_vers.day,
        boot_vers.year,
        boot_vers.cfg);
}



//*****************************************************************************
//
// ver_cmd() - VER command handler
//
// ver          : show ALL program Versions
//*****************************************************************************
int ver_cmd(int argc, char *argv[])
{
	console_newline();
    show_nc_vers();
    show_nc_serno();

    console_newline();
    show_nc_boot_vers();


    can_get_es_ver(0);  // request EC App Vers
    // Note: version is shown when rcv'd

    can_get_es_ver(1);  // request EC Boot Vers
    // Note: version is shown when rcv'd

    can_get_ds_ver(0);  // request FP App Vers
    // Note: version is shown when rcv'd

    can_get_ds_ver(1);  // request FP Boot Vers
    // Note: version is shown when rcv'd
    can_act_wait();     // wait for complete

	console_newline();

    //
    // Return success.
    //
    return(0);
}

/*---------------------------------------------------------------------------------
|   elcc_update() - handle misc. ELCC update tasks
|
|   This routine is called every 10msec from the main loop
|   to process NC State tasks including sending command data
|   to the EC processor via the CAN bus etc.
|----------------------------------------------------------------------------------
*/
void elcc_update(void)
{
    unsigned ch;
    unsigned short val1, val2;
    static unsigned short cmd_seq;
    static unsigned short wait_ec1;

    // Track NC State
    switch(nc_state){

        case NC_IDLE_ST:
            if((EC1_ok)
                && (ec1_stat.sys_state > SYS_INIT_ST))  {  // EC has woken up..
                // Note: if EC goes down, don't issue CAN_ACT cmds

                port_cfg_cnt = 0;  // need to read Port CFG from EC
                if(can_act_idle()){
                    can_send_act(ACT_RESEND, 0, 0, 0, 0);   // request all CAN data be refreshed
                    can_send_flag = 0;
                    set_nc_state(NC_INIT_ST);
                }
            }

            // We cannot process TDS cmds here, so just send
            // response as best we can
            else if(TdsCmd.cmd){
                TdsCmd.cmd = 0;  // cmd completed
                SvrCmdRsp(TdsCmd.rsp, TdsCmd.arg.cmd[0]);
                TdsCmd.rsp = 0;
            }
            break;

        case NC_INIT_ST:
            // Wait until all items are received from EC
            if(port_cfg_cnt < 32){
                if(can_act_idle()){
                    // Get next Port Config data
                    can_send_act(ACT_GET_PCFG,
                            port_cfg_cnt & 0x01,  // 0:part 1, 1:part2
                            port_cfg_cnt >> 1,     // ch: 0-15
                            0,
                            0);
                }
                // note: port_cfg_cnt is incremented when response comes in can_decode_act()
            }
            else if(port_cfg_cnt == 32){
                if(can_act_idle()){
                    can_send_act(ACT_CLR_RST, 0, 0, 0, 0);
                }
            }
            else {   // all 32 parts are here
                // wait for RESET flag to be cleared
                if(!(ec1_stat.sys_flags & RESET_FLAG)){
                    set_nc_state(NC_RUN_ST);
                }
            }

            // We cannot process TDS cmds here, so just send
            // response as best we can
            if(TdsCmd.cmd){
                TdsCmd.cmd = 0;  // cmd completed
                SvrCmdRsp(TdsCmd.rsp, TdsCmd.arg.cmd[0]);
                TdsCmd.rsp = 0;
            }
            break;

        case NC_RUN_ST:   // 2
            // If EC resets, re-read port config
            if((ec1_stat.sys_flags & RESET_FLAG)    // EC resets
                || (can_send_flag)                   // handle RESEND cmd
                || (ec1_stat.sys_state == SYS_INIT_ST))  {  // EC doesn't wakeup
                set_nc_state(NC_IDLE_ST);
            }
            else if(TdsCmd.cmd == SETSWILCK_MID){
                if(can_act_idle()){
                	// Handle SW Interlock (don't change state)
                	can_send_act(ACT_SW_LOCK, 0, TdsCmd.arg.cmd[0], 0, 0);
                	TdsCmd.cmd = 0;  // cmd completed

                	// send response after EC1 msg arrives (with new Mode)
                	wait_ec1 = 1;
                }
            }
            else if(TdsCmd.rsp == SETSWILCK_RSP){
                if(!can_act_idle()){
                	// wait until ACT Cmd finishes
                }
                else if(wait_ec1){
                	// get first EC1 after CAN ACT finishes
                	wait_ec1 = 0;
                	wait_ec1_flag = 1;
                }
                else if(!wait_ec1_flag) {
                   	// Cmd was sent - now wait for EC1 update before sending response to TDS
               		SvrCmdRsp(TdsCmd.rsp, 0);
               		TdsCmd.rsp = 0;
                }
            }
            else if(TdsCmd.cmd == SETCFG_MID){
                set_nc_state(NC_SET_CFG_ST);
                port_cfg_cnt = 0;
                log_printf("Setting new Port Confg...");
            }
            else if(TdsCmd.cmd){
                // Handle new cmd from TDS
                set_nc_state(NC_TDS_CMD_ST);
            }
            break;

        case NC_SET_CFG_ST:   // 3
            // Handle new PORT config from TDS
            if(port_cfg_cnt < 32){
                if(can_act_idle()){
                    ch = port_cfg_cnt >> 1;  // ch: 0-15
                    if(port_cfg_cnt & 0x01) {  // 1:part2
                        can_send_act(ACT_SET_PCFG,
                                1,    // part 2
                                ch,  // ch: 0-15
                                tds_port_cfg[ch].cfg_rsv1,
                                tds_port_cfg[ch].cfg_rsv2);

                        if(can_verbose > 2) {
                            log_printf("New PCFG[%u], r1:%04X r2:%04X",
                                ch, tds_port_cfg[ch].cfg_rsv1, tds_port_cfg[ch].cfg_rsv2);
                        }
                    }
                    else {  // 0:Part 1
                        can_send_act(ACT_SET_PCFG,
                                0,   // part 1
                                ch,  // ch: 0-15
                                tds_port_cfg[ch].cfg_id,
                                tds_port_cfg[ch].cfg_escap + (tds_port_cfg[ch].cfg_lkcap<<8));
                        if(can_verbose > 2) {
                            log_printf("New PCFG[%u], ID:%u escap:%02X lkcap:%02X ",
                                ch, tds_port_cfg[ch].cfg_id, tds_port_cfg[ch].cfg_escap, tds_port_cfg[ch].cfg_lkcap);

                        }
                    }
                }
                // note: port_cfg_cnt is incremented when response comes in can_decode_act()
            }
            else {  // all parts sent
                can_send_act(ACT_SAV_PCFG, 0, 0, 0, 0);   // save Port Config in NV
                tds_new_cfg = 0;   // command is done (signal response to TDS)
                set_nc_state(NC_RUN_ST);
                log_printf("New Port Confg complete\n");
                if(TdsCmd.cmd == SETCFG_MID){
                    // send cmd response to TDS
                    SvrCmdRsp(TdsCmd.rsp, 0);
                    TdsCmd.cmd = 0;
                }
            }
            break;

        case NC_TDS_CMD_ST:   // 4
            // Handle Command from TDS
            // - send data to EC, then wait for updates to return

            if(TdsCmd.cmd) {
                if (can_act_idle()){
                    if(svr_verbose >= 2)
                        log_printf("TdsCmd:%d", TdsCmd.cmd);
                    switch(TdsCmd.cmd) {
                        // Take actions according to command type
                        case REBOOT_MID:
                            if(cmd_seq == 0){
                                // step 1: reset display
                                can_rst_ds();
                                cmd_seq = 1;
                            }
                            else {
                                // Step 2: send EC RESET cmd
                                can_send_act(ACT_RST, 0, 0x55AA, 0, 0);
                                wait_delay = 5;   // wait 50ms
                                TdsCmd.cmd = 0;
                                cmd_seq = 0;   // reset for next cmd
                            }
                            break;

                        case GETVERS_MID:
                            // ask for version from EC
                            switch(TdsCmd.arg.cmd[0]){
                            case 0:    // EC App
                            case 1:    // EC Boot
                                can_send_act(ACT_GET_VER, TdsCmd.arg.cmd[0], 0, 0, 0);
                                break;
                            case 4:    // FP App
                                can_get_ds_ver(0);
                                break;
                            case 5:     // FP Boot
                                can_get_ds_ver(1);
                                break;
                            }
                            wait_delay = 5;   // wait 50ms
                            TdsCmd.cmd = 0;  // cmd completed
                            break;

                        case SETMODE_MID:
                            can_send_act(ACT_RUN_MODE, 0, TdsCmd.arg.cmd[0], 0, 0);
                            // send response after EC1 msg arrives (with new Mode)
                            // Note: ELCC needs 50ms to update sys_state
                            wait_delay = 10;   // wait 100ms
                            wait_ec1 = 1;     // wait for EC1
                            TdsCmd.cmd = 0;  // cmd completed
                            break;

                        case CLRFLTS_MID:
                            can_send_act(ACT_CLR_FLT, 0, 0, 0, 0);
                            // send response after EC1 msg arrives (with new Mode)
                            wait_delay = 5;   // wait 50ms
                            wait_ec1 = 1;     // wait for EC1
                            TdsCmd.cmd = 0;  // cmd completed
                            break;

                        case SETDOUT_MID:
                            val1 = ((TdsCmd.arg.cmd[0]-1)&0xFF)    // Port 0-15
                                   + (((TdsCmd.arg.cmd[1]-1)&0xFF) << 8);   // output: 0-3
                            val2 = TdsCmd.arg.cmd[2];   // 0:Off, 1:On
                            can_send_act(ACT_SET_DOUT, 0, val1, val2, 0);
                            wait_delay = 10; // wait 100ms for all DIBs to get updates
                            TdsCmd.cmd = 0;  // cmd completed
                            break;

                        case PLSDOUT_MID:
                            val1 = ((TdsCmd.arg.cmd[0]-1)&0xFF)    // Port 0-15
                                   + (((TdsCmd.arg.cmd[1]-1)&0xFF) << 8);   // output: 0-3
                            val2 = TdsCmd.arg.cmd[2];   // 0:Off, 1:On
                            can_send_act(ACT_PLS_DOUT, 0, val1, val2, 0);
                            wait_delay = 10;   // wait 100ms for all DIBs to get updates
                            TdsCmd.cmd = 0;  // cmd completed
                            break;

                        case SETENB_MID:
                            can_send_act(ACT_SET_ENB, 0, tds_lock_enb, 0, 0);
                            // send response after all DB1 msgs arrive (with new lock state)
                            wait_delay = 5;   // wait 50ms (good measure)
                            TdsCmd.cmd = 0;  // cmd completed

                            // Note:  Updated enables are returned by the CAN_ACT message response
                            //       and the DIB states are updated directly by that, so that the
                            //       response to the UCC will show the new enable states.

                            // We rarely return back ENB status to TDS (0 should 1 etc) on a change.
                            // Is it possible that a spontaneous DIB status is reported which causes old value
                            // to be reported to TDS?

                            break;

                    //  case SETSWILCK_MID:
                    //      can_send_act(ACT_SW_LOCK, 0, TdsCmd.arg.cmd[0], 0, 0);
                    //      // send response after EC1 msg arrives (with new Mode)
                    //      wait_ec1_flag = 1;
                    //      break;

                        default:  // unknown cmd type
                            TdsCmd.cmd = 0;  // ignore
                            break;

                    }  // end switch
                }  // if idle()
            }  // if tds.cmd
            else if(!can_act_idle()){
                // wait while CAN_ACT is sent
            }
            else if(wait_delay){
                // time delay before response
                wait_delay--;    // each count is 10ms
            }
            else if(wait_ec1){
            	// wait for next EC1 message AFTER ACT Idle finishes
            	wait_ec1_flag = 1;
            	wait_ec1 = 0;
            }
            else if(wait_ec1_flag){
                // do nothing until EC responses have come in..
            }
            else {
                // handle TDS response
                if(TdsCmd.rsp == REBOOT_RSP){
                    do_reset(0);   // bye-bye!
                }
                else {
                    // Now that EC data has been refreshed,
                    // Format and send TDS response
                    SvrCmdRsp(TdsCmd.rsp, TdsCmd.arg.cmd[0]);
                    set_nc_state(NC_RUN_ST);
                }
                TdsCmd.rsp = 0;
            }
            break;
    }
}

void set_nc_state(
    unsigned short new_st)
{
    int i;

    if(new_st != nc_state){
        nc_state = new_st;
        i = new_st;
        if(i > NUM_NCST)
            i = NUM_NCST;
        log_printf("nc_state:%u - %s", nc_state, ncst_nam[i]);
    }
}
/*
|---------------------------------------------------------------
|   SHW_EC_VER() - show EC Version
|---------------------------------------------------------------
*/
void shw_ec_ver(void){
    shw_ver(dev_vers_nam[0], &ec_vers);
}

/*
|---------------------------------------------------------------
|   SHW_EC_BOOT_VER() - show EC Boot Version
|---------------------------------------------------------------
*/
void shw_ec_boot_ver(void){
    shw_ver(dev_vers_nam[1], &ec_boot_vers);
}

/*
|---------------------------------------------------------------
|   SHW_FP_VER() - show FP Version
|---------------------------------------------------------------
*/
void shw_fp_ver(void){
    shw_ver(dev_vers_nam[4], &fp_vers);
}

/*
|---------------------------------------------------------------
|   SHW_FP_BOOT_VER() - show FP Boot Version
|---------------------------------------------------------------
*/
void shw_fp_boot_ver(void){
    shw_ver(dev_vers_nam[5], &fp_boot_vers);
}

/*
|---------------------------------------------------------------
|   SHW_VER() - show Version
|---------------------------------------------------------------
*/
void shw_ver(const char *devnam, tDevVers *pvers){
    console_printf("%s %u.%02u - %d/%02d/%02d  serno:%u",
        devnam,    // device name string
        pvers->major,
        pvers->minor,
        pvers->month,
        pvers->day,
        pvers->year,
        pvers->serno
        );
}

/*
|---------------------------------------------------------------
|   SHW_TIME_OF_DAY() - print Time of Day
|
|   This routines requires approx. 256usec with time stamp
|   or 175us without time stamp.
|---------------------------------------------------------------
*/
void shw_time_of_day(void)
{
	tTime tod;
    unsigned long now;

//    GPIOPinWrite(GPIO_PORTB_BASE, GPIO_PIN_1, GPIO_PIN_1);  // PB1 High
    now = elcc_time; // freeze time

    // Add optional GMT Offset for time zone
    now += gmt_offset * 60*60;

 	// Convert from Seconds to Time of Day structures
 	ulocaltime(now, &tod);

 	log_printf("Time: %u/%02u/%02u %02u:%02u:%02u",
 	    tod.ucMon+1,   // Month (Jan=0)
     	tod.ucMday,    // Day of Month (1-31)
     	tod.usYear,    // Year:  2011
        tod.ucHour,    // 0-23
        tod.ucMin,     // 0-59
        tod.ucSec      // 0-59
 	);
//    GPIOPinWrite(GPIO_PORTB_BASE, GPIO_PIN_1, 0);  // PB1 low

}

/*
|---------------------------------------------------------------
|   WDOG_INIT() - initialize Watchdog Timer
|
|   Call once at startup to optionally initialize Wdog Timer.
|
|   The watchdog timer will RESET the MCU if not continuously
|   reset within the timeout period.
|
|   Note:  The Wdog Interrupt feature is not used, therefore
|          the timer is set to expire in 1/2 the total period.
|          The RESET occurs after the timer expires twice.
|
|   Wdog period is set by global value, initialized from
|   NVCFG[] to be 500mS default.
|---------------------------------------------------------------
*/
void wdog_init(void)
{

    SysCtlPeripheralEnable(SYSCTL_PERIPH_WDOG0);   // Enable WDOG Peripheral
	if((wdog_period != 0)   // 0=Disabled
			&& (rotsw != 9)){   // skip WDOG if ROTSW = 9
	    // IntEnable(INT_WATCHDOG);  // Enable WDOG Interrupt
		WatchdogReloadSet(WATCHDOG0_BASE, (SysCtlClockGet() / 2000) * wdog_period);   // Set WDOG Reload Period
	    WatchdogResetEnable(WATCHDOG0_BASE);  // Enable reset generation from the watchdog timer.
	    WatchdogEnable(WATCHDOG0_BASE);   // Enable the watchdog timer.
		log_printf("WdogPeriod:%ums ", wdog_period);

	    wdog_enb = 1;
	}
	else {
	    wdog_enb = 0;
		log_printf("Wdog Disabled");
	}
}


/*
|---------------------------------------------------------------
|   WDOG_CLEAR() - strobe watchdog timer
|
|   Call from main loop task to strobe watchdog.
|---------------------------------------------------------------
*/
void wdog_clear(void)
{
	if(wdog_enb){  // 1=Enabled
        GPIOPinWrite(GPIO_PORTE_BASE, GPIO_PIN_1, 0);  // ST2_LED ON
		WatchdogIntClear(WATCHDOG0_BASE);  // restart wdog timer
        GPIOPinWrite(GPIO_PORTE_BASE, GPIO_PIN_1, GPIO_PIN_1);  // ST2_LED OFF
	}
}

/*
|---------------------------------------------------------------
|   SHOW_RESET_CAUSE() - print cause of MCU Reset
|---------------------------------------------------------------
*/
void show_reset_cause(long reset_cause){

	log_printf("ResetCause: %02Xh -", reset_cause);
	if(reset_cause & SYSCTL_CAUSE_LDO)
		console_printf("LDO ");
	if(reset_cause & SYSCTL_CAUSE_SW)
		console_printf("SW ");
	if(reset_cause & SYSCTL_CAUSE_WDOG)
		console_printf("WDOG ");
	if(reset_cause & SYSCTL_CAUSE_BOR)
		console_printf("BOR ");
	if(reset_cause & SYSCTL_CAUSE_POR)
		console_printf("POR ");
	if(reset_cause & SYSCTL_CAUSE_EXT)
		console_printf("EXT ");
}


