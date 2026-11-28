#include "../obk_config.h"

#if ENABLE_DRIVER_IRREMOTEESP
// drv_ir_new.cpp - IRremoteESP8266

extern "C" {
	// these cause error: conflicting declaration of 'int bk_wlan_mcu_suppress_and_sleep(unsigned int)' with 'C' linkage
#include "../new_common.h"

#include "../new_pins.h"
#include "../new_cfg.h"
#include "../logging/logging.h"
#include "../obk_config.h"
#include "../cmnds/cmd_public.h"
#include "../hal/hal_pins.h"
#include "../hal/hal_generic.h"
#include "../hal/hal_hwtimer.h"

#if PLATFORM_BEKEN
#include "include.h"
#include "arm_arch.h"
#elif PLATFORM_LN882H || PLATFORM_LN8825
#define delay_ms OS_MsDelay
#elif PLATFORM_RTL8710B
	int __wrap_atoi(const char* str);
	char* _strncpy(char* dest, const char* src, size_t count);
	int _sscanf_patch(const char* buf, const char* fmt, ...);
//#undef sscanf
#endif

// why can;t I call this?
#include "../mqtt/new_mqtt.h"

	unsigned long ir_counter = 0;
	uint8_t gEnableIRSendWhilstReceive = 0;
	uint32_t gIRProtocolEnable = 0xFFFFFFFF;
	// 0 == active low.  1 = active hi
	uint8_t gIRPinPolarity = 0;

	extern int my_strnicmp(const char* a, const char* b, int len);
	extern unsigned int g_timeMs;
}


#include "drv_ir.h"

//#define USE_IRREMOTE_HPP_AS_PLAIN_INCLUDE 1
#undef read
#undef write
#undef send
//#define PROGMEM


//#define NO_LED_FEEDBACK_CODE 1

//typedef unsigned char uint_fast8_t;
typedef unsigned short uint16_t;

#define __FlashStringHelper char

// dummy functions
#if PLATFORM_BEKEN
void noInterrupts() { }
void interrupts() { }
void delay(int n) { }
void delayMicroseconds(int n) { }
unsigned long millis()
{
	return 0;
}
unsigned long micros()
{
	return 0;
}
#else
void noInterrupts() { taskENTER_CRITICAL(); }
void interrupts() { taskEXIT_CRITICAL(); }
void delay(int n) { delay_ms(n); }
void delayMicroseconds(int n) { HAL_Delay_us(n); }
unsigned long millis()
{
	return g_timeMs;
}
unsigned long micros()
{
	return g_timeMs * 1000;
}
#endif


class Print {
public:
	void println(const char *p) {
		return;
	}
	void print(...) {
		return;
	}
};

Print Serial;




#define EXTERNAL_IR_TIMER_ISR

//////////////////////////////////////////
// our external timer interrupt stuff
// this will have already been done
#define TIMER_RESET_INTR_PENDING


// #  if defined(ISR)
// #undef ISR
// #  endif
// #define ISR void IR_ISR

// THIS function is defined in src/libraries/IRremoteESP8266/src/IRrecv.cpp
extern "C" void DRV_IR_ISR(void* arg);
extern void IR_ISR(float period_us);

static int8_t ir_chan = -1;
static float ir_periodus = 50;   // крок ISR, мкс; змінюється командою IRPeriod
static uint32_t ir_period_int = 50;  // integer copy of period for the tick-mode ISR
static int ir_tick_mode = 0;         // 0 = legacy float ISR, 1 = integer tick ISR (IRTick on/off)
static int ir_blocking = 0;          // IRBlocking 1: IRSendRaw sends with interrupts off, edges timed by HAL_Delay_us
static int ir_precise_on = 0;        // IRPrecise N: 1 = tick mode applied to all transmissions
static float ir_precise_normal_period = 50;  // period to restore when IRPrecise 0

void timerConfigForReceive() {
	// nothing here`
}

void _timerConfigForReceive() {
	ir_counter = 0;

	ir_chan = HAL_RequestHWTimer(ir_periodus, &ir_periodus, DRV_IR_ISR, NULL);
	ir_period_int = (uint32_t)(ir_periodus + 0.5f);
	if (ir_period_int < 1) ir_period_int = 1;
	ADDLOG_INFO(LOG_FEATURE_IR, (char *)"ir timer %u, %.2f us period", ir_chan, ir_periodus);
}

static void timer_enable() {
}
static void timer_disable() {
}
static void _timer_enable() {
	HAL_HWTimerStart(ir_chan);
	ADDLOG_INFO(LOG_FEATURE_IR, (char *)"ir timer enabled %u", ir_chan);
}
static void _timer_disable() {
	HAL_HWTimerStop(ir_chan);
	ADDLOG_INFO(LOG_FEATURE_IR, (char *)"ir timer disabled %u", ir_chan);
}

#define TIMER_ENABLE_RECEIVE_INTR timer_enable();
#define TIMER_DISABLE_RECEIVE_INTR timer_disable();

//////////////////////////////////////////

class SpoofIrReceiver {
public:
	static void restartAfterSend() {

	}
};

SpoofIrReceiver IrReceiver;

#include "../libraries/IRremoteESP8266/src/IRremoteESP8266.h"
#include "../libraries/IRremoteESP8266/src/IRsend.h"
#include "../libraries/IRremoteESP8266/src/IRrecv.h"
#include "../libraries/IRremoteESP8266/src/IRutils.h"
#ifdef ENABLE_IRAC
#include "../libraries/IRremoteESP8266/src/IRac.h"
#endif
#include "../libraries/IRremoteESP8266/src/IRproto.h"
#include "../libraries/IRremoteESP8266/src/digitalWriteFast.h"

// override aspects of sending for our own interrupt driven sends
// basically, IRsend calls mark(us) and space(us) to send.
// we simply note the numbers into a rolling buffer, assume the first is a mark()
// and then every 50us service the rolling buffer, changing the PWM from 0 duty to 50% duty
// appropriately.
#define SEND_MAXBITS 128

// last duty written to PWM; -1 = unknown (forces a write)
static int ir_last_duty = -1;

class myIRsend : public IRsend {
public:
	myIRsend(uint_fast8_t aSendPin) :IRsend(aSendPin) {
		sendPin = aSendPin;
		our_us = 0;
		our_ms = 0;
		our_tick_us = 0;
		currentFreq = 0;
		tick_carry = 0;
		resetsendqueue();
	}
	~myIRsend() { }


	uint32_t millis() {
		return our_ms;
	}

	void delay(long int ms) {
		// add a pure delay to our queue
		space(ms * 1000);
	}

	// tick mode: convert microseconds to whole ticks, carrying the rounding residue
	// so that the cumulative error stays within one tick. Never returns 0.
	int32_t toQueueValue(uint32_t us) {
		if (!ir_tick_mode) return (int32_t)us;
		float p = ir_periodus;
		if (p < 1.0f) p = 1.0f;
		float total = (float)us + tick_carry;
		int32_t ticks = (int32_t)(total / p);
		if (ticks < 1) ticks = 1;
		tick_carry = total - (float)ticks * p;
		return ticks;
	}

	uint16_t mark(uint16_t aMarkMicros) {
		// sends a high for aMarkMicros
		uint32_t newtimein = (timein + 1) % (SEND_MAXBITS * 2);
		if (newtimein != timeout) {
			// store mark bits in highest +ve bit of count
			times[timein] = toQueueValue(aMarkMicros) | 0x10000000;
			timein = newtimein;
			timecount++;
			timecounttotal++;
		}
		else {
			overflows++;
		}
		return 1;
	}

	void space(uint32_t aMarkMicros) {
		// sends a low for aMarkMicros
		uint32_t newtimein = (timein + 1) % (SEND_MAXBITS * 2);
		if (newtimein != timeout) {
			times[timein] = toQueueValue(aMarkMicros);
			timein = newtimein;
			timecount++;
			timecounttotal++;
		}
		else {
			overflows++;
		}
	}

	void enableIROut(uint32_t freq, uint8_t duty=50) {
		//uint_fast8_t aFrequencyKHz
		if (freq < 1000)  // Were we given kHz? Supports the old call usage.
			freq *= 1000;
		if(duty<1)
			duty=1;
		pwmduty = duty;

		if (currentFreq != freq) {
			ADDLOG_INFO(LOG_FEATURE_IR, (char *)"enableIROut %d freq %d duty",(int)freq, (int)duty);
			currentFreq = freq;
			HAL_PIN_PWM_Start(sendPin, freq);
			ir_last_duty = -1;
		}
	}

	void resetsendqueue() {
		// sends a low for aMarkMicros
		timein = timeout = 0;
		timecount = 0;
		overflows = 0;
		currentsendtime = 0;
		currentbitval = 0;
		timecounttotal = 0;
		tick_carry = 0;
	}
	int32_t times[SEND_MAXBITS * 2]; // enough for 128 bits
	volatile unsigned short timein;
	volatile unsigned short timeout;
	volatile unsigned short timecount;
	volatile unsigned short overflows;
	uint32_t timecounttotal;

	int32_t getsendqueue() {
		int32_t val = 0;
		if (timein != timeout) {
			val = times[timeout];
			timeout = (timeout + 1) % (SEND_MAXBITS * 2);
			timecount--;
		}
		return val;
	}
	float tick_carry;        // rounding residue in microseconds (tick mode)
	int currentsendtime;
	int currentbitval;

	uint8_t sendPin;
	uint32_t pwmduty;
	uint32_t currentFreq;

	uint32_t our_ms;
	uint32_t our_tick_us;   // integer microsecond accumulator for tick mode
	float our_us;
};


// our send/receive instances
myIRsend *pIRsend = NULL;
IRrecv *ourReceiver = NULL;

// apply pin level through PWM, only when it changes
static inline void ir_apply_pin(myIRsend *s, int pinval) {
	uint32_t duty = s->pwmduty;
	if (!pinval) {
		duty = gIRPinPolarity ? 50 : 0;
	}
	if ((int)duty != ir_last_duty) {
		HAL_PIN_PWM_Update(s->sendPin, duty);
		ir_last_duty = (int)duty;
	}
}

// legacy ISR: float arithmetic, remainder correction per element (IRTick off)
static int ir_isr_legacy(myIRsend *s) {
	int sending = 0;
	s->our_us += ir_periodus;
	if (s->our_us > 1000) {
		s->our_ms++;
		s->our_us -= 1000;
	}
	if (s->currentsendtime) {
		sending = 1;
		s->currentsendtime -= ir_periodus;
		if (s->currentsendtime <= 0) {
			int32_t remains = s->currentsendtime;
			int32_t newtime = s->getsendqueue();
			if (0 == newtime) {
				s->currentsendtime = 0;
				s->currentbitval = 0;
			}
			else {
				s->currentbitval = (newtime & 0x10000000) ? 1 : 0;
				s->currentsendtime = (newtime & 0xfffffff);
				s->currentsendtime += remains;
			}
		}
	}
	else {
		int32_t newtime = s->getsendqueue();
		if (!newtime) {
			s->currentsendtime = 0;
			s->currentbitval = 0;
		}
		else {
			sending = 1;
			s->currentsendtime = (newtime & 0xfffffff);
			s->currentbitval = (newtime & 0x10000000) ? 1 : 0;
		}
	}
	ir_apply_pin(s, s->currentbitval);
	return sending;
}

// tick ISR: no float. Queue values are already tick counts (see toQueueValue),
// each element lasts exactly that many ticks.
static int ir_isr_ticks(myIRsend *s) {
	int sending = 0;
	s->our_tick_us += ir_period_int;
	if (s->our_tick_us > 1000) {
		s->our_ms++;
		s->our_tick_us -= 1000;
	}
	if (s->currentsendtime == 0) {
		int32_t v = s->getsendqueue();
		if (v == 0) {
			s->currentbitval = 0;
		}
		else {
			s->currentbitval = (v & 0x10000000) ? 1 : 0;
			s->currentsendtime = v & 0xfffffff;
		}
	}
	if (s->currentsendtime > 0) {
		sending = 1;
		s->currentsendtime--;
	}
	ir_apply_pin(s, s->currentbitval);
	return sending;
}

// this is our ISR.
// it is called every period (IRPeriod), keep it short.
extern "C" void DRV_IR_ISR(void* arg)
{
	int sending = 0;
	if (pIRsend) {
		if (ir_tick_mode) {
			sending = ir_isr_ticks(pIRsend);
		}
		else {
			sending = ir_isr_legacy(pIRsend);
		}
	}

	// is someone really wants rx and TX at the same time, then allow it.
	if (gEnableIRSendWhilstReceive) {
		sending = 0;
	}

	// don't receive if we are currently sending
	if (ourReceiver && !sending){
		IR_ISR(ir_periodus);
	}
	ir_counter++;
}


extern "C" commandResult_t IR_Send_Cmd(const void *context, const char *cmd, const char *args_in, int cmdFlags) {
	if (!args_in) return CMD_RES_NOT_ENOUGH_ARGUMENTS;
	char args[128];
	strncpy(args, args_in, sizeof(args) - 1);
	args[sizeof(args) - 1] = 0;

	// split arg at hyphen;
	char *p = args;
	while (*p && (*p != '-') && (*p != ' ')) {
		p++;
	}

	if ((*p != '-') && (*p != ' ')) {
		// try to decode "new" format, separated by comma
		// the format is bits,0xDATA[,repeat]
		char *p = args;
		while (*p && (*p != ',')) {
			p++;
		}
		if(*p==',')
		{
			*p='\0';
			decode_type_t protocol = strToDecodeType(args);
			p++;
			char *_bits=p;
			while (*p && (*p != ',')) {
				p++;
			}
			if(*p==',')
			{
				*p='\0';
				uint16_t bits = (uint16_t)strtol(_bits,NULL,10);
				p++;
				if(bits<=64)
				{
					char *_data=p;
					uint64_t data =  strtoll(_data,&p,16);
					if(protocol!=decode_type_t::UNKNOWN)
					{
						int repeats=1;
						if(*p==',')
							repeats=strtol(p+1,NULL,10);
						
						if( pIRsend->send(protocol,data,bits,repeats) )
						{
							pIRsend->delay(100);
							ADDLOG_INFO(LOG_FEATURE_IR, (char *)"IR send %s: protocol %d bits %d data 0x%llX repeats %d", args, (int)protocol, (int)bits, (long long int)data, (int)repeats);
							return CMD_RES_OK;
						} else {
							ADDLOG_ERROR(LOG_FEATURE_IR, (char *)"IR can't send %s: protocol %d bits data 0x%llX repeats %d", args, (int)protocol, (long long int)data, (int)repeats);
							return CMD_RES_BAD_ARGUMENT;
						}
					}
				} else {
					// TODO: implement longer protocols
					ADDLOG_ERROR(LOG_FEATURE_IR, (char *)"IRSend currently only protocol with up to 64bits are supported", args);
					return CMD_RES_BAD_ARGUMENT;
				}
			} 
		}
		ADDLOG_ERROR(LOG_FEATURE_IR, (char *)"IRSend cmnd not valid [%s] not like [NEC-0-1A] or [NEC 0 1A 1] or [NEC,bits,0xDATA,[repeat]]", args);
 		return CMD_RES_BAD_ARGUMENT;
	}

	*p='\0';
	decode_type_t protocol = strToDecodeType(args);
	if(hasACState(protocol))
	{
		ADDLOG_ERROR(LOG_FEATURE_IR, (char *)"IRSend can't send AC commands", args);
		return CMD_RES_BAD_ARGUMENT;
	}
	p++;
	int addr = strtol(p, &p, 16);
	if ((*p != '-') && (*p != ' ')) {
		ADDLOG_ERROR(LOG_FEATURE_IR, (char *)"IRSend cmnd not valid [%s] not like [NEC-0-1A] or [NEC 0 1A 1].", args);
		return CMD_RES_BAD_ARGUMENT;
	}
	p++;
	int command = strtol(p, &p, 16);

	int repeats = 0;

	if ((*p == '-') || (*p == ' ')) {
		p++;
		repeats = strtol(p, &p, 16);
	}

	if (pIRsend) {
		bool success = true;  // Assume success.

		switch(protocol)
		{
			case decode_type_t::RC5:
				pIRsend->sendRC5((uint64_t)pIRsend->encodeRC5(addr,command));
				break;
			case decode_type_t::RC6:
				pIRsend->sendRC6((uint64_t)pIRsend->encodeRC6(addr,command));
				break;
			case decode_type_t::NEC:
				pIRsend->sendNEC((uint64_t)pIRsend->encodeNEC(addr,command));
				break;
			case decode_type_t::PANASONIC:
				pIRsend->sendPanasonic((uint16_t)addr,(uint32_t)command);
				break;
			case decode_type_t::JVC:
				pIRsend->sendJVC((uint64_t)pIRsend->encodeJVC(addr,command));
				break;
			case decode_type_t::SAMSUNG:
				pIRsend->sendSAMSUNG((uint64_t)pIRsend->encodeSAMSUNG(addr,command));
				break;
			case decode_type_t::LG:
				pIRsend->sendLG((uint64_t)pIRsend->encodeLG(addr,command));
				break;
			default:
				ADDLOG_ERROR(LOG_FEATURE_IR, (char *)"IR send %s protocol not supported", args);
				return CMD_RES_ERROR;
				break;
		};

		// add a 100ms delay after command
		// NOTE: this is NOT a delay here.  it adds 100ms 'space' in the TX queue
		pIRsend->delay(100);

		ADDLOG_INFO(LOG_FEATURE_IR, (char *)"IR send %s protocol %d addr 0x%X cmd 0x%X repeats %d", args, (int)protocol, (int)addr, (int)command, (int)repeats);
		return CMD_RES_OK;
	}
	else {
		ADDLOG_INFO(LOG_FEATURE_IR, (char *)"IR NOT send (no IRsend running) %s protocol %d addr 0x%X cmd 0x%X repeats %d", args, (int)protocol, (int)addr, (int)command, (int)repeats);
	}
	return CMD_RES_ERROR;
}

// IRPeriod <us> - change ISR tick period at runtime (5..1000 us).
// Without argument shows the current period.
extern "C" commandResult_t IR_Period_Cmd(const void *context, const char *cmd, const char *args_in, int cmdFlags) {
	if (!args_in || !*args_in) {
		ADDLOG_INFO(LOG_FEATURE_IR, (char *)"IRPeriod: current period %.2f us", ir_periodus);
		return CMD_RES_OK;
	}
	long req = strtol(args_in, NULL, 10);
	if (req < 1 || req > 1000) {
		ADDLOG_ERROR(LOG_FEATURE_IR, (char *)"IRPeriod: value %d out of range 1..1000 us", (int)req);
		return CMD_RES_BAD_ARGUMENT;
	}
	if (ir_chan < 0) {
		ADDLOG_ERROR(LOG_FEATURE_IR, (char *)"IRPeriod: IR timer is not running");
		return CMD_RES_ERROR;
	}
	if (pIRsend && (pIRsend->timecount > 0 || pIRsend->currentsendtime != 0)) {
		ADDLOG_ERROR(LOG_FEATURE_IR, (char *)"IRPeriod: transmission in progress, try again later");
		return CMD_RES_ERROR;
	}

	float old_period = ir_periodus;

	_timer_disable();
	HAL_HWTimerDeinit(ir_chan);
	ir_chan = -1;

	ir_periodus = (float)req;
	ir_last_duty = -1;
	_timerConfigForReceive();   // HAL writes the real period back into ir_periodus
	if (ir_chan < 0) {
		// HAL refused the new period: put the old one back so IR keeps working
		ADDLOG_ERROR(LOG_FEATURE_IR, (char *)"IRPeriod: HAL refused %d us, restoring %.2f us", (int)req, old_period);
		ir_periodus = old_period;
		_timerConfigForReceive();
		if (ir_chan >= 0) {
			_timer_enable();
		}
		else {
			ADDLOG_ERROR(LOG_FEATURE_IR, (char *)"IRPeriod: timer lost, reboot required");
		}
		return CMD_RES_ERROR;
	}
	_timer_enable();

	ADDLOG_INFO(LOG_FEATURE_IR, (char *)"IRPeriod: requested %d us, HAL actual %.2f us", (int)req, ir_periodus);
	return CMD_RES_OK;
}

// IRTick on|off - integer tick ISR (no float in interrupt) on/off. No arg shows mode.
extern "C" commandResult_t IR_Tick_Cmd(const void *context, const char *cmd, const char *args_in, int cmdFlags) {
	if (!args_in || !*args_in) {
		ADDLOG_INFO(LOG_FEATURE_IR, (char *)"IRTick: mode %s, period %.2f us", ir_tick_mode ? "on" : "off", ir_periodus);
		return CMD_RES_OK;
	}
	int newmode;
	if (!my_strnicmp(args_in, "on", 2)) newmode = 1;
	else if (!my_strnicmp(args_in, "off", 3)) newmode = 0;
	else {
		ADDLOG_ERROR(LOG_FEATURE_IR, (char *)"IRTick: use 'IRTick on' or 'IRTick off'");
		return CMD_RES_BAD_ARGUMENT;
	}
	if (!pIRsend) {
		ADDLOG_ERROR(LOG_FEATURE_IR, (char *)"IRTick: IRsend not initialized");
		return CMD_RES_ERROR;
	}
	if (newmode == ir_tick_mode) {
		ADDLOG_INFO(LOG_FEATURE_IR, (char *)"IRTick: already %s", newmode ? "on" : "off");
		return CMD_RES_OK;
	}
	if (pIRsend->timecount > 0 || pIRsend->currentsendtime != 0) {
		ADDLOG_ERROR(LOG_FEATURE_IR, (char *)"IRTick: transmission in progress, try again later");
		return CMD_RES_ERROR;
	}
	ir_tick_mode = newmode;
	if (!newmode) ir_precise_on = 0;
	pIRsend->tick_carry = 0;
	pIRsend->currentbitval = 0;
	ir_last_duty = -1;
	ADDLOG_INFO(LOG_FEATURE_IR, (char *)"IRTick: mode set to %s (period %.2f us)", newmode ? "on" : "off", ir_periodus);
	return CMD_RES_OK;
}

extern "C" commandResult_t IR_Enable(const void *context, const char *cmd, const char *args_in, int cmdFlags) {
	if (!args_in || !args_in[0]) {
		ADDLOG_ERROR(LOG_FEATURE_IR, (char *)"IREnable expects arguments");
		return CMD_RES_NOT_ENOUGH_ARGUMENTS;
	}

	char args[128];
	strncpy(args, args_in, sizeof(args)-1);
	args[sizeof(args)-1] = 0;
	char *p = args;
	int enable = 1;
	if (!my_strnicmp(p, "RXTX", 4)) {
		p += 4;
		if (*p == ' ') {
			p++;
			if (*p) {
				enable = atoi(p);
			}
		}
		gEnableIRSendWhilstReceive = enable;
		ADDLOG_INFO(LOG_FEATURE_IR, (char *)"IREnable RX whilst TX enable set %d", enable);
		return CMD_RES_OK;
	}

	if (!my_strnicmp(p, "invert", 6)) {
		// default normal.
		enable = 0;
		p += 6;
		if (*p == ' ') {
			p++;
			if (*p) {
				enable = atoi(p);
			}
		}
		gIRPinPolarity = enable;
		ADDLOG_INFO(LOG_FEATURE_IR, (char *)"IREnable invert set %d", enable);
		return CMD_RES_OK;
	}


	// find length of first arg.
	while (*p && (*p != ' ')) {
		p++;
	}

	//int numProtocols = sizeof(ProtocolNames)/sizeof(*ProtocolNames);
	#if 0 // number of protocols now is 125 
	// TODO: reimpleemnt this using bigger mask
	int numProtocols = 0;
	int ournamelen = (p - args);
	int protocol = -1;
	for (int i = 0; i < numProtocols; i++) {
		const char *name = "Unknown"; //= ProtocolNames[i];
		int namelen = strlen(name);
		if (!my_strnicmp(name, args, namelen) && (ournamelen == namelen)) {
			protocol = i;
			break;
		}
	}
	if (*p == ' ') {
		p++;
		if (*p) {
			enable = atoi(p);
		}
	}

	uint32_t thisbit = (1 << protocol);
	if (protocol < 0) {
		ADDLOG_INFO(LOG_FEATURE_IR, (char *)"IREnable invalid protocol %s", args);
		return CMD_RES_BAD_ARGUMENT;
	}
	else {
		//ADDLOG_INFO(LOG_FEATURE_IR, (char *)"IREnable found protocol %s(%d), enable %d from %s, bitmask 0x%08X", ProtocolNames[protocol], protocol, enable, p, thisbit);
	}
	if (enable) {
		gIRProtocolEnable = gIRProtocolEnable | thisbit;
	}
	else {
		gIRProtocolEnable = gIRProtocolEnable & (~thisbit);
	}
	ADDLOG_INFO(LOG_FEATURE_IR, (char *)"IREnable Protocol mask now 0x%08X", gIRProtocolEnable);
	#endif //TODO
	return CMD_RES_OK;
}


extern "C" commandResult_t IR_Param(const void *context, const char *cmd, const char *args_in, int cmdFlags) {
	if (!args_in || !args_in[0]) {
		ADDLOG_ERROR(LOG_FEATURE_IR, (char *)"IRParam expects two arguments");
		return CMD_RES_NOT_ENOUGH_ARGUMENTS;
	}

	if(!ourReceiver)
	{
		ADDLOG_ERROR(LOG_FEATURE_IR, (char *)"IRParam: IR receiver disabled");
		return CMD_RES_BAD_ARGUMENT;
	}

	// Set higher if you get lots of random short UNKNOWN messages when nothing
	// should be sending a message.
	// Set lower if you are sure your setup is working, but it doesn't see messages
	// from your device. (e.g. Other IR remotes work.)
	// NOTE: Set this value very high to effectively turn off UNKNOWN detection.	
	int kMinUnknownSize = 12;

	// How much percentage lee way do we give to incoming signals in order to match
	// it?
	// e.g. +/- 25% (default) to an expected value of 500 would mean matching a
	//      value between 375 & 625 inclusive.
	// Note: Default is 25(%). Going to a value >= 50(%) will cause some protocols
	//       to no longer match correctly. In normal situations you probably do not
	//       need to adjust this value. Typically that's when the library detects
	//       your remote's message some of the time, but not all of the time.
	int kTolerancePercentage = 25;  // kTolerance is normally 25%

	int res = sscanf(args_in, "%d %d", &kMinUnknownSize, &kTolerancePercentage);

	if(res!=2)
	{
		ADDLOG_ERROR(LOG_FEATURE_IR, (char *)"IRParam invalid parameters %s", args_in);
		return CMD_RES_BAD_ARGUMENT;
	}
	ourReceiver->setUnknownThreshold(kMinUnknownSize);
	ourReceiver->setTolerance(kTolerancePercentage);

	ADDLOG_INFO(LOG_FEATURE_IR, (char *)"IRParam MinUnknownSize: %d  Noice tolerance: %d%%", kMinUnknownSize,kTolerancePercentage);
	return CMD_RES_OK;
}



#ifdef ENABLE_IRAC
extern "C" commandResult_t IR_AC_Cmd(const void *context, const char *cmd, const char *args_in, int cmdFlags) {
	if (!args_in) return CMD_RES_NOT_ENOUGH_ARGUMENTS;

	char args[64];
	strncpy(args, args_in, sizeof(args) - 1);
	args[sizeof(args) - 1] = 0;

	// split arg at hyphen;
	char *p = args;
	while (*p && (*p != '-') && (*p != ' ')) {
		p++;
	}
	int ournamelen = (p - args);
	if ((*p != '-') && (*p != ' ')) {
		ADDLOG_ERROR(LOG_FEATURE_IR, (char *)"IRAC cmnd not valid [%s] ", args);
		return CMD_RES_BAD_ARGUMENT;
	}
	//	decode_type_t protocol = strToDecodeType(args);

	ADDLOG_ERROR(LOG_FEATURE_IR, (char *)"IRAC cmnd not implemented yet", args);

	return CMD_RES_OK;
}
#endif //ENABLE_IRAC

// Blocking send: timer ISR is stopped and interrupts are disabled for the whole frame.
// Each element is applied as PWM gate state and held with HAL_Delay_us.
// No ISR and no tick queue are involved, so the timing does not depend on the period.
static void ir_send_blocking(const uint32_t *t, uint16_t n) {
	uint32_t space_duty = gIRPinPolarity ? 50 : 0;
	_timer_disable();
	noInterrupts();
	for (uint16_t i = 0; i < n; i++) {
		uint32_t duty = (i & 1) ? space_duty : pIRsend->pwmduty;   // even = mark, odd = space
		HAL_PIN_PWM_Update(pIRsend->sendPin, duty);
		HAL_Delay_us((int)t[i]);
	}
	HAL_PIN_PWM_Update(pIRsend->sendPin, space_duty);
	interrupts();
	_timer_enable();
	ir_last_duty = -1;
}

// IRBlocking 0|1 - 0 = normal (queue + ISR), 1 = blocking precise send for IRSendRaw.
// While blocking is on, receiving is paused during each send (the timer is stopped).
extern "C" commandResult_t IR_Blocking_Cmd(const void *context, const char *cmd, const char *args_in, int cmdFlags) {
	if (!args_in || !*args_in) {
		ADDLOG_INFO(LOG_FEATURE_IR, (char *)"IRBlocking: %s", ir_blocking ? "on" : "off");
		return CMD_RES_OK;
	}
	int newmode;
	if (args_in[0] == '1' || !my_strnicmp(args_in, "on", 2)) newmode = 1;
	else if (args_in[0] == '0' || !my_strnicmp(args_in, "off", 3)) newmode = 0;
	else {
		ADDLOG_ERROR(LOG_FEATURE_IR, (char *)"IRBlocking: use 0 or 1");
		return CMD_RES_BAD_ARGUMENT;
	}
	if (pIRsend && (pIRsend->timecount > 0 || pIRsend->currentsendtime != 0)) {
		ADDLOG_ERROR(LOG_FEATURE_IR, (char *)"IRBlocking: transmission in progress, try again later");
		return CMD_RES_ERROR;
	}
	ir_blocking = newmode;
	ADDLOG_INFO(LOG_FEATURE_IR, (char *)"IRBlocking: %s", newmode ? "on (precise blocking send)" : "off (normal)");
	return CMD_RES_OK;
}

extern "C" commandResult_t IR_SendRaw_Cmd(const void *context, const char *cmd, const char *args_in, int cmdFlags) {
	if (!args_in || !*args_in) {
		ADDLOG_ERROR(LOG_FEATURE_IR, (char *)"IRSendRaw: no arguments");
		return CMD_RES_NOT_ENOUGH_ARGUMENTS;
	}
	if (!pIRsend) {
		ADDLOG_ERROR(LOG_FEATURE_IR, (char *)"IRSendRaw: IRsend not initialized (check pin role)");
		return CMD_RES_ERROR;
	}

	const char *p = args_in;
	while (*p == ' ' || *p == '\t') p++;

	uint16_t freq = 38; // Частота в кГц за замовчуванням
	if (*p == 'f' || *p == 'F') {
		char *freqEnd = NULL;
		long parsedFreq = strtol(p + 1, &freqEnd, 10);
		if (freqEnd != (p + 1) && parsedFreq >= 10 && parsedFreq <= 100) {
			freq = (uint16_t)parsedFreq;
		} else {
			ADDLOG_WARN(LOG_FEATURE_IR, (char *)"IRSendRaw: invalid freq, using default 38kHz");
		}
		p = freqEnd;
	}

	// Попередній підрахунок кількості елементів
	uint16_t maxCount = 0;
	const char *scan = p;
	while (*scan) {
		while (*scan == ' ' || *scan == ',' || *scan == '\t' || *scan == '+' || *scan == '-') scan++;
		if (!*scan) break;
		char *endptr = NULL;
		long val = strtol(scan, &endptr, 10);
		if (scan == endptr) { scan++; continue; }
		scan = endptr;
		if (val > 0) maxCount++;
	}

	if (maxCount == 0) {
		ADDLOG_ERROR(LOG_FEATURE_IR, (char *)"IRSendRaw: no valid timings found");
		return CMD_RES_BAD_ARGUMENT;
	}

	uint32_t *rawData = (uint32_t *)malloc(maxCount * sizeof(uint32_t));
	if (!rawData) {
		ADDLOG_ERROR(LOG_FEATURE_IR, (char *)"IRSendRaw: out of memory for %d items", maxCount);
		return CMD_RES_ERROR;
	}

	uint16_t count = 0;
	while (*p && count < maxCount) {
		while (*p == ' ' || *p == ',' || *p == '\t' || *p == '+' || *p == '-') p++;
		if (!*p) break;
		char *endptr = NULL;
		long val = strtol(p, &endptr, 10);
		if (p == endptr) { p++; continue; }
		p = endptr;
		if (val <= 0) {
			ADDLOG_ERROR(LOG_FEATURE_IR, (char *)"IRSendRaw: zero/invalid timing at index %d, frame rejected", (int)count);
			free(rawData);
			return CMD_RES_BAD_ARGUMENT;
		}
		if (val > 100000) val = 100000;
		rawData[count++] = (uint32_t)val;
	}

	// Дочекатися завершення попередньої посилки перед зміною частоти або стартом нової
	int waitPrev = 0;
	while (pIRsend->timecount > 0 && waitPrev < 200) {
		rtos_delay_milliseconds(5);
		waitPrev++;
	}

	pIRsend->enableIROut(freq);

	if (ir_blocking) {
		ir_send_blocking(rawData, count);
		rtos_delay_milliseconds(100);     // trailing gap, same as the queue path
		free(rawData);
		ADDLOG_INFO(LOG_FEATURE_IR, (char *)"IRSendRaw: BLOCKING sent %d timings at %dkHz", count, freq);
		return CMD_RES_OK;
	}

	// Відправка без ліміту SEND_MAXBITS з очікуванням звільнення буфера
	for (uint16_t i = 0; i < count; i++) {
		int safety = 0;
		while (pIRsend->timecount >= (SEND_MAXBITS * 2 - 10) && safety < 500) {
			rtos_delay_milliseconds(5);
			safety++;
		}
		if (i & 1) {
			pIRsend->space(rawData[i]);
		} else {
			uint16_t markVal = (rawData[i] > 65535) ? 65535 : (uint16_t)rawData[i];
			pIRsend->mark(markVal);
		}
	}

	pIRsend->delay(100);
	free(rawData);

	ADDLOG_INFO(LOG_FEATURE_IR, (char *)"IRSendRaw: sent %d timings at %dkHz", count, freq);
	return CMD_RES_OK;
}

// IRPrecise <us>
//   0        - disable precise mode, restore the period used before it was enabled
//   1..1000  - enable precise mode: tick ISR with this period for ALL IR transmissions
// Without argument shows the state.
extern "C" commandResult_t IR_Precise_Cmd(const void *context, const char *cmd, const char *args_in, int cmdFlags) {
	if (!args_in || !*args_in) {
		ADDLOG_INFO(LOG_FEATURE_IR, (char *)"IRPrecise: %s, period %.2f us", ir_precise_on ? "on" : "off", ir_periodus);
		return CMD_RES_OK;
	}
	if (!pIRsend) {
		ADDLOG_ERROR(LOG_FEATURE_IR, (char *)"IRPrecise: IRsend not initialized");
		return CMD_RES_ERROR;
	}
	long req = strtol(args_in, NULL, 10);
	if (req < 0 || req > 1000) {
		ADDLOG_ERROR(LOG_FEATURE_IR, (char *)"IRPrecise: use 0 (off) or 1..1000 us");
		return CMD_RES_BAD_ARGUMENT;
	}
	if (pIRsend->timecount > 0 || pIRsend->currentsendtime != 0) {
		ADDLOG_ERROR(LOG_FEATURE_IR, (char *)"IRPrecise: transmission in progress, try again later");
		return CMD_RES_ERROR;
	}

	char buf[16];

	if (req == 0) {
		if (!ir_precise_on) {
			ADDLOG_INFO(LOG_FEATURE_IR, (char *)"IRPrecise: already off");
			return CMD_RES_OK;
		}
		IR_Tick_Cmd(NULL, NULL, "off", 0);          // also clears ir_precise_on
		snprintf(buf, sizeof(buf), "%d", (int)(ir_precise_normal_period + 0.5f));
		IR_Period_Cmd(NULL, NULL, buf, 0);
		ADDLOG_INFO(LOG_FEATURE_IR, (char *)"IRPrecise: off, period restored to %.2f us", ir_periodus);
		return CMD_RES_OK;
	}

	// enable (or change period while enabled)
	if (!ir_precise_on) {
		ir_precise_normal_period = ir_periodus;
	}
	snprintf(buf, sizeof(buf), "%ld", req);
	if (IR_Period_Cmd(NULL, NULL, buf, 0) != CMD_RES_OK) {
		// IR_Period_Cmd already restored the old period
		return CMD_RES_ERROR;
	}
	if (!ir_precise_on) {
		if (IR_Tick_Cmd(NULL, NULL, "on", 0) != CMD_RES_OK) {
			snprintf(buf, sizeof(buf), "%d", (int)(ir_precise_normal_period + 0.5f));
			IR_Period_Cmd(NULL, NULL, buf, 0);
			return CMD_RES_ERROR;
		}
		ir_precise_on = 1;
	}
	ADDLOG_INFO(LOG_FEATURE_IR, (char *)"IRPrecise: on, period %.2f us, applied to all IR transmissions", ir_periodus);
	return CMD_RES_OK;
}


// test routine to start IR RX and TX
// currently fixed pins for testing.
extern "C" void DRV_IR_Init() {
	ADDLOG_INFO(LOG_FEATURE_IR, (char *)"Log from extern C CPP");

	int pin = -1; //9;// PWM3/25
	int txpin = -1; //24;// PWM3/25
	bool pup = true;

	// allow user to change them
	pin = PIN_FindPinIndexForRole(IOR_IRRecv, pin);
	if(pin == -1)
	{
		pin = PIN_FindPinIndexForRole(IOR_IRRecv_nPup, pin);
		if(pin >= 0) pup = false;
	}
	txpin = PIN_FindPinIndexForRole(IOR_IRSend, txpin);

	if (ourReceiver){
	     IRrecv *temp = ourReceiver;
	     ourReceiver = NULL;
	     delete temp;
	 }
	ADDLOG_INFO(LOG_FEATURE_IR, (char *)"DRV_IR_Init: recv pin %i", pin);
	if ((pin >= 0) || (txpin >= 0)) {
	}
	else {
		_timer_disable();
	}

	if (pin >= 0) {
		// setup IRrecv pin as input
		//bk_gpio_config_input_pup((GPIO_INDEX)pin); // enabled by enableIRIn

		//TODO: we should specify buffer size (now set to 1024), timeout (now 90ms) and tolerance 
		 ourReceiver = new IRrecv(pin);
		 ourReceiver->enableIRIn(pup);
	}

	if (pIRsend) {
		myIRsend *pIRsendTemp = pIRsend;
		pIRsend = NULL;
		delete pIRsendTemp;
	}

	if (txpin >= 0) {
		// is this pin capable of PWM?
		if (HAL_PIN_CanThisPinBePWM(txpin)) {
			uint32_t pwmfrequency = 38000;
			myIRsend *pIRsendTemp = new myIRsend((uint_fast8_t)txpin);
			pIRsendTemp->resetsendqueue();
			pIRsendTemp->enableIROut(pwmfrequency, 50);

			pIRsend = pIRsendTemp;

			//cmddetail:{"name":"IRSend","args":"[PROT-ADDR-CMD-REP]",
			//cmddetail:"descr":"Sends IR commands in the form PROT-ADDR-CMD-REP, e.g. NEC-1-1A-0",
			//cmddetail:"fn":"IR_Send_Cmd","file":"driver/drv_ir_new.cpp","requires":"ENABLE_DRIVER_IRREMOTEESP (IRremoteESP8266)",
			//cmddetail:"examples":""}
			CMD_RegisterCommand("IRSend", IR_Send_Cmd, NULL);
			//cmddetail:{"name":"IRAC","args":"[TODO]",
			//cmddetail:"descr":"Sends IR commands for HVAC control (TODO)",
			//cmddetail:"fn":"IR_AC_Cmd","file":"driver/drv_ir_new.cpp","requires":"ENABLE_DRIVER_IRREMOTEESP (IRremoteESP8266)",
			//cmddetail:"examples":""}
			#ifdef ENABLE_IRAC
			CMD_RegisterCommand("IRAC", IR_AC_Cmd, NULL);
			#endif //ENABLE_IRAC
			//cmddetail:{"name":"IREnable","args":"[Str][1or0]",
			//cmddetail:"descr":"Enable/disable aspects of IR.  IREnable RXTX 0/1 - enable Rx whilst Tx.  IREnable [protocolname] 0/1 - enable/disable a specified protocol",
			//cmddetail:"fn":"IR_Enable","file":"driver/drv_ir_new.cpp","requires":"ENABLE_DRIVER_IRREMOTEESP (IRremoteESP8266)",
			//cmddetail:"examples":""}
			CMD_RegisterCommand("IREnable",IR_Enable, NULL);
			//cmddetail:{"name":"IRParam","args":"[MinSize] [Noise Threshold]",
			//cmddetail:"descr":"Set minimal size of the message and noise threshold",
			//cmddetail:"fn":"IR_Param","file":"driver/drv_ir_new.cpp","requires":"ENABLE_DRIVER_IRREMOTEESP (IRremoteESP8266)",
			//cmddetail:"examples":""}
			CMD_RegisterCommand("IRParam",IR_Param, NULL);
			//cmddetail:{"name":"IRPeriod","args":"[us]",
			//cmddetail:"descr":"Set IR ISR tick period in microseconds (5..1000). No arg shows current value",
			//cmddetail:"fn":"IR_Period_Cmd","file":"driver/drv_ir_new.cpp","requires":"ENABLE_DRIVER_IRREMOTEESP (IRremoteESP8266)",
			//cmddetail:"examples":""}
			CMD_RegisterCommand("IRPeriod", IR_Period_Cmd, NULL);
			//cmddetail:{"name":"IRTick","args":"[on|off]",
			//cmddetail:"descr":"Integer tick mode for IR TX (no float in ISR). Changes only when no transmission is in progress",
			//cmddetail:"fn":"IR_Tick_Cmd","file":"driver/drv_ir_new.cpp","requires":"ENABLE_DRIVER_IRREMOTEESP (IRremoteESP8266)",
			//cmddetail:"examples":""}
			CMD_RegisterCommand("IRTick", IR_Tick_Cmd, NULL);
			//cmddetail:{"name":"IRPrecise","args":"[us]",
			//cmddetail:"descr":"0 = disable precise IR TX mode, 1..1000 = enable tick mode with this period for all transmissions",
			//cmddetail:"fn":"IR_Precise_Cmd","file":"driver/drv_ir_new.cpp","requires":"ENABLE_DRIVER_IRREMOTEESP (IRremoteESP8266)",
			//cmddetail:"examples":""}
			CMD_RegisterCommand("IRPrecise", IR_Precise_Cmd, NULL);
			//cmddetail:{"name":"IRBlocking","args":"[0|1]",
			//cmddetail:"descr":"1 = IRSendRaw sends with interrupts off and HAL_Delay_us timing (precise, pauses RX); 0 = normal",
			//cmddetail:"fn":"IR_Blocking_Cmd","file":"driver/drv_ir_new.cpp","requires":"ENABLE_DRIVER_IRREMOTEESP (IRremoteESP8266)",
			//cmddetail:"examples":""}
			CMD_RegisterCommand("IRBlocking", IR_Blocking_Cmd, NULL);
			CMD_RegisterCommand("IRSendRaw", IR_SendRaw_Cmd, NULL);
		}
	}
	if ((pin >= 0) || (txpin >= 0)) {
		// both tx and rx need the interrupt
		_timerConfigForReceive();
		delay_ms(10);
		_timer_enable();
	}
}

extern "C" void DRV_IR_Deinit()
{
	_timer_disable();
	HAL_HWTimerDeinit(ir_chan);
}

void dump(decode_results *results) {
	// Dumps out the decode_results structure.
	// Call this after IRrecv::decode()
	ADDLOG_INFO(LOG_FEATURE_IR, resultToHumanReadableBasic(results).c_str());

	#ifdef ENABLE_IRAC
	if (hasACState(results->decode_type))
	{
		ADDLOG_INFO(LOG_FEATURE_IR, IRAcUtils::resultAcToString(results).c_str());
	}
	#endif
}



// Logs the raw timings of a received frame in the same format as IRSendRaw:
// +mark,-space,+mark,... (rawbuf[0] is the leading gap and is skipped).
// Printed in lines of 20 values so the log buffer is not overflowed.
static void ir_log_raw(const decode_results *r) {
	if (!r || !r->rawbuf || r->rawlen < 2) {
		ADDLOG_INFO(LOG_FEATURE_IR, (char *)"IR RAW: no raw data");
		return;
	}
	const int per_line = 20;
	char line[320];
	int len = 0;
	int count = 0;
	line[0] = 0;
	for (uint16_t i = 1; i < r->rawlen; i++) {
		uint32_t us = (uint32_t)(r->rawbuf[i] * ir_periodus + 0.5f);
		len += snprintf(line + len, sizeof(line) - len, "%s%c%u",
			count ? "," : "", (i & 1) ? '+' : '-', (unsigned)us);
		count++;
		if (count == per_line || i == r->rawlen - 1) {
			ADDLOG_INFO(LOG_FEATURE_IR, (char *)"IR RAW: %s", line);
			len = 0;
			count = 0;
			line[0] = 0;
		}
	}
}

////////////////////////////////////////////////////
// this polls the IR receive to see if there was any IR received
extern "C" void DRV_IR_RunFrame() {
	// Debug-only check to see if the timer interrupt is running
	if (ir_counter) {
		//ADDLOG_INFO(LOG_FEATURE_IR, (char *)"IR counter: %u", ir_counter);
	}
	if (pIRsend) {
		if (pIRsend->overflows) {
			ADDLOG_DEBUG(LOG_FEATURE_IR, (char *)"##### IR send overflows %d", (int)pIRsend->overflows);
			pIRsend->resetsendqueue();
		}
		else {
			//ADDLOG_INFO(LOG_FEATURE_IR, (char *)"IR send count %d remains %d currentus %d", (int)pIRsend->timecounttotal, (int)pIRsend->timecount, (int)pIRsend->currentsendtime);
		}
	}


	if (ourReceiver) {
		decode_results results;
		if (ourReceiver->decode(&results)) {
			// TODO: find a better way?
			String proto_name = typeToString(results.decode_type, results.repeat).c_str();

			#if 0 // TODO: implement different masking
			if (!(gIRProtocolEnable & (1 << (int)results.decode_type))) {
				ADDLOG_INFO(LOG_FEATURE_IR, (char *)"IR decode ignore masked protocol %s (%d) - mask 0x%08X", proto_name.c_str(), (int)results.decode_type, gIRProtocolEnable);
			}
			#endif

			//dump(&results);
			// 'UNKNOWN' protocol is by default disabled in flags
			// This is because I am getting a lot of 'UNKNOWN' spam with no IR signals in room
			if (((results.decode_type != decode_type_t::UNKNOWN) ||
				(results.decode_type == decode_type_t::UNKNOWN && CFG_HasFlag(OBK_FLAG_IR_ALLOW_UNKNOWN))) //&&
				// only process if this protocol is enabled.  all by default.
				//(gIRProtocolEnable & (1 << (int)results.decode_type)
				) {
				String lastIrReceived = String((int)results.decode_type, 16) + "," + resultToHexidecimal(&results);

				if (!hasACState(results.decode_type))
					lastIrReceived += "," + String((int)results.bits);
				else
					ADDLOG_INFO(LOG_FEATURE_IR, "Received AC code:%s",proto_name.c_str());

				char out[128];

				int repeat = results.repeat?0:1; // not sure how to deal with this

				if (results.decode_type == decode_type_t::UNKNOWN) {
					//snprintf(out, sizeof(out), "IR_RAW 0x%lX %d", (unsigned long)results.decodedRawData, repeat);
					snprintf(out, sizeof(out), "IR %s %s", "Unknown", lastIrReceived.c_str());
					ADDLOG_INFO(LOG_FEATURE_IR, (char *)out);
					ir_log_raw(&results);
				}
				else if (!hasACState(results.decode_type)) {
					snprintf(out, sizeof(out), "IR %s %lX %lX %d", proto_name.c_str(), (long int)results.address, (long int)results.command, repeat);
					ADDLOG_INFO(LOG_FEATURE_IR, (char *)out);
					// show new format too
					snprintf(out, sizeof(out), "IR %s,%d,%s", proto_name.c_str(), (int)results.bits, resultToHexidecimal(&results).c_str());
					ADDLOG_INFO(LOG_FEATURE_IR, (char *)out);
				} else {
					#ifdef ENABLE_IRAC
					String description = IRAcUtils::resultAcToString(&results);
					ADDLOG_INFO(LOG_FEATURE_IR, (char *)"IRAC %s", description.c_str());
					#endif //ENABLE_IRAC
				}
				// if user wants us to publish every received IR data, do it now
				if (CFG_HasFlag(OBK_FLAG_IR_PUBLISH_RECEIVED)) {

					// another flag required?
					int publishrepeats = 1;

					if (publishrepeats || !repeat) {
						//ADDLOG_INFO(LOG_FEATURE_IR, (char *)"IR MQTT publish %s", out);

						uint32_t counter_in = ir_counter;
						MQTT_PublishMain_StringString("ir", lastIrReceived.c_str(), 0);
						uint32_t counter_dur = (uint32_t)(((ir_counter - counter_in) * ir_periodus) / 1000.0f);
						ADDLOG_INFO(LOG_FEATURE_IR, (char *)"IR MQTT publish %s took %dms", out, counter_dur);
					}
					else {
						ADDLOG_INFO(LOG_FEATURE_IR, (char *)out);
					}
				}

				if (CFG_HasFlag(OBK_FLAG_IR_PUBLISH_RECEIVED_IN_JSON)) {
					// {"IrReceived":{"Protocol":"RC_5","Bits":0x1,"Data":"0xC"}}
					//
					String _data=resultToHexidecimal(&results);
					snprintf(out, sizeof(out), "{\"IrReceived\":{\"Protocol\":\"%s\",\"Bits\":%i,\"Data\":\"%s\"}}",
						proto_name.c_str(), (int)results.bits, _data.c_str());
					MQTT_PublishMain_StringString("RESULT", out, OBK_PUBLISH_FLAG_FORCE_REMOVE_GET);
				}

				if (results.decode_type != decode_type_t::UNKNOWN) {
					snprintf(out, sizeof(out), "%X", results.command);
					int tgType = 0;
					switch (results.decode_type)
					{
					case decode_type_t::NEC:
						tgType = CMD_EVENT_IR_NEC;
						break;
					case decode_type_t::SAMSUNG:
						tgType = CMD_EVENT_IR_SAMSUNG;
						break;
					case decode_type_t::SHARP:
						tgType = CMD_EVENT_IR_SHARP;
						break;
					case decode_type_t::RC5:
						tgType = CMD_EVENT_IR_RC5;
						break;
					case decode_type_t::RC6:
						tgType = CMD_EVENT_IR_RC6;
						break;
					case decode_type_t::SONY:
						tgType = CMD_EVENT_IR_SONY;
						break;
					default:
						break;
					}

					// we should include repeat here?
					// e.g. on/off button should not toggle on repeats, but up/down probably should eat them.
					uint32_t counter_in = ir_counter;
					EventHandlers_FireEvent2(tgType, results.address, results.command);
					uint32_t counter_dur = (uint32_t)(((ir_counter - counter_in) * ir_periodus) / 1000.0f);
					ADDLOG_DEBUG(LOG_FEATURE_IR, (char *)"IR fire event took %dms", counter_dur);
				}
			} else {
				ADDLOG_INFO(LOG_FEATURE_IR, "Received Unknown IR ");
				ir_log_raw(&results);
			}
			/*
			* !!!Important!!! Enable receiving of the next value,
			* since receiving has stopped after the end of the current received data packet.
			*/
			ourReceiver->resume(); // Enable receiving of the next value
		}
	}
}


#ifdef TEST_CPP
// routines to test C++
class cpptest2 {
public:
	int initialised;
	cpptest2() {
		// remove else static class may kill us!!!ADDLOG_INFO(LOG_FEATURE_IR, "Log from Class constructor");
		initialised = 42;
	};
	~cpptest2() {
		initialised = 24;
		ADDLOG_INFO(LOG_FEATURE_IR, (char *)"Log from Class destructor");
	}

	void print() {
		ADDLOG_INFO(LOG_FEATURE_IR, (char *)"Log from Class %d", initialised);
	}
};

cpptest2 staticclass;

void cpptest() {
	ADDLOG_INFO(LOG_FEATURE_IR, (char *)"Log from CPP");
	cpptest2 test;
	test.print();
	cpptest2 *test2 = new cpptest2();
	test2->print();
	ADDLOG_INFO(LOG_FEATURE_IR, (char *)"Log from static class (is it initialised?):");
	staticclass.print();
}
#endif

#endif
