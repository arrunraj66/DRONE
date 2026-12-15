// sim_extras.h: SIMULATOR ONLY. Fills the "extras" the link sends (where on earth, what the battery says) from the
// simulated world. On the real board the same struct is filled from the GPS receiver and the power module instead.
#pragma once
#include "geo.h"
#include "hal_sim.h"
#include "mav_vehicle.h"

inline LinkExtras extras_from_sim(HalSim& hal, const geo::Origin& home, const QuadParams& qp) {
    LinkExtras x;
    const QuadState& s = hal.sim().s;
    geo::from_local(s.pos, home, x.lat_deg, x.lon_deg, x.alt_msl_m);
    x.vel_ned = s.vel;
    if (qp.battery.cells > 0) {
        x.volts = hal.sim().volts();  x.amps = hal.sim().amps();
        if (qp.battery.capacity_ah > 0 && s.charge_ah >= 0) x.remaining_pct = 100.0 * s.charge_ah / qp.battery.capacity_ah;
    }
    return x;
}
