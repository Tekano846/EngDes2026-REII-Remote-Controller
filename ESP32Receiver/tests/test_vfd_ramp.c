#include <assert.h>
#include <stdio.h>
#include "vfd_ramp.h"
int main(void) {
    const unsigned full=40000, intervals=200;
    unsigned p=0;
    for(unsigned i=0;i<full;i++) p=vfd_ramp_tick(p,full,false);
    assert(p==full && vfd_ramp_index(p,full,intervals)==200);
    assert(vfd_ramp_tick(p,full,false)==full);
    for(unsigned i=0;i<full/2;i++) p=vfd_ramp_tick(p,full,true);
    assert(p==20000 && vfd_ramp_index(p,full,intervals)==100);
    for(unsigned i=0;i<full/2;i++) p=vfd_ramp_tick(p,full,true);
    assert(p==0 && vfd_ramp_tick(p,full,true)==0);
    for(unsigned i=0;i<10000;i++) p=vfd_ramp_tick(p,full,false);
    assert(vfd_ramp_index(p,full,intervals)==50);
    for(unsigned i=0;i<9999;i++) p=vfd_ramp_tick(p,full,true);
    assert(p==1); assert(vfd_ramp_tick(p,full,true)==0);
    assert(vfd_target_position(1,full)==0);
    assert(vfd_target_position(50,full)==0);
    assert(vfd_target_position(1000,full)==full);
    assert(vfd_target_position(2000,full)==full);
    unsigned mid=vfd_target_position(500,full);
    assert(mid==18947);
    p=0;
    for(unsigned i=0;i<full;i++) p=vfd_ramp_toward(p,mid);
    assert(p==mid);
    for(unsigned i=0;i<full-mid;i++) p=vfd_ramp_toward(p,full);
    assert(p==full);
    unsigned low=vfd_target_position(250,full);
    for(unsigned i=0;i<full-low;i++) p=vfd_ramp_toward(p,low);
    assert(p==low && vfd_ramp_toward(p,low)==low);
    for(unsigned i=0;i<low;i++) p=vfd_ramp_toward(p,0);
    assert(p==0);
    puts("PASS: shared VFD ramp full-range and partial stops, endpoint saturation");
}
