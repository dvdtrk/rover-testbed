// motor_logic.h

// Hardware-independent logic for the byte-protocol build using command packets, duty ramp and overcurrent trip.
// No Pico SDK calls.

#ifndef MOTOR_LOGIC_H
#define MOTOR_LOGIC_H

#include <math.h>
#include <stdbool.h>
#include <stdint.h>

// Command packet ---------------------------------------------------------------------------------------------
// 3 bytes: PKT_SYNC, speed, checksum

//	speed = signed byte, percent duty, -100 (full backward) to +100 (full forward)
//	checksum = PKT_SYNC, XOR	 ,speed

// PKT_SYNC (0x80) is outside the valid speed range, so a speed byte can never be mistaken for a sync byte,
// and a stray sync byte followed by a real packet recovers on the real packet's own sync byte.

// Single bytes 0x01 / 0x02 / 0x03 (forward / backward / stop) are the simple commands, accepted when enabled.
// They drive at SIMPLE_DUTY.

#define PKT_SYNC        0x80
#define SIMPLE_FORWARD  0x01
#define SIMPLE_BACKWARD 0x02
#define SIMPLE_STOP     0x03
#define SIMPLE_DUTY     0.5f
#define RX_GAP_MS       50 // a half-received packet older than this is dropped

enum {RX_IDLE = 0, RX_SPEED, RX_CHECK};

typedef struct{
	uint8_t  state;
	int8_t   speed;
	uint32_t last_byte_ms;
}rx_parser_t;

// Feeds one received byte to the parser.
// Returns true when a complete command arrived
// *duty then holds -1.0 to +1.0.
static inline bool rx_feed(rx_parser_t *p, uint8_t byte, uint32_t now_ms, bool accept_simple, float *duty){
	if (p->state != RX_IDLE && (now_ms - p->last_byte_ms) > RX_GAP_MS){
		p->state = RX_IDLE;
	}
	p->last_byte_ms = now_ms;

	switch (p->state){
	case RX_IDLE:
		if (byte == PKT_SYNC){
			p->state = RX_SPEED;
			return false;
		}
		if (accept_simple){
			if (byte == SIMPLE_FORWARD)  {*duty =  SIMPLE_DUTY; return true;}
			if (byte == SIMPLE_BACKWARD) {*duty = -SIMPLE_DUTY; return true;}
			if (byte == SIMPLE_STOP)     {*duty = 0.0f;         return true;}
		}
		return false;

	case RX_SPEED:
		if ((int8_t)byte < -100 || (int8_t)byte > 100){
			// Not a valid speed. A sync byte here restarts the packet.
			p->state = (byte == PKT_SYNC) ? RX_SPEED : RX_IDLE;
			return false;
		}
		p->speed = (int8_t)byte;
		p->state = RX_CHECK;
		return false;

	default: // RX_CHECK
		p->state = RX_IDLE;
		if (byte == (uint8_t)(PKT_SYNC ^ (uint8_t)p->speed)){
			*duty = p->speed / 100.0f;
			return true;
		}
		// Bad checksum, a sync byte here may start the next packet.
		if (byte == PKT_SYNC) p->state = RX_SPEED;
		return false;
	}
}

// Duty ramp --------------------------------------------------------------------
// Moves current toward target by at most max_step.
static inline float ramp_toward(float current, float target, float max_step){
	float d = target - current;
	if (d >  max_step) return current + max_step;
	if (d < -max_step) return current - max_step;
	return target;
}

// Overcurrent trip ----------------------------------------------------------------
// The current is low-pass filtered, and the side trips only when the filtered value
// stays above the limit for hold_ms. Single-sample spikes (seen at stops and reversals)
// never trip it. A trip latches until oc_clear() succeeds.
typedef struct{
	float    filt; // filtered current, amps
	bool     over; // currently above the limit
	uint32_t over_since; // when it goes above the limit
	bool     tripped; // latched
}overcurrent_t;

static inline void oc_init(overcurrent_t *o){
	o->filt = 0.0f;
	o->over = false;
	o->over_since = 0;
	o->tripped = false;
}

// Adds one sample. Returns true while tripped.
static inline bool oc_update(overcurrent_t *o, float amps, uint32_t now_ms, float limit, uint32_t hold_ms, float alpha){
	o->filt += alpha * (amps - o->filt);

	if (fabsf(o->filt) > limit){
		if (!o->over){
			o->over = true;
			o->over_since = now_ms;
		}else if ((now_ms - o->over_since) >= hold_ms){
			o->tripped = true;
		}
	}else{
		o->over = false;
	}
	return o->tripped;
}

// Clears a trip if the filtered current is back under the limit.
static inline bool oc_clear(overcurrent_t *o, float limit){
	if (fabsf(o->filt) < limit){
		o->tripped = false;
		o->over = false;
		return true;
	}
	return false;
}

#endif
