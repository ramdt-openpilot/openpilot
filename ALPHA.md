# sunnypilot longitudinal control testing, Ram 1500 + Camry: public alpha

**Untested alpha software.** Earlier versions have been driven on one Ram 1500 and one 2018 Camry. **This version (Green Goblin) moved to sunnypilot's newest base, 2027.001.000. It has been driven on one Ram 1500 so far, and not yet in the Camry.** It may brake late, brake when it shouldn't, or not stop. You are the driver: keep your hands on the wheel, your foot ready, and take over whenever it does something you don't like. Do not use it if you are not prepared to supervise it every second.

Install URL: `installer.comma.ai/ramdt-openpilot/RamCam-alpha` (the device updates its own operating system, AGNOS, on first boot).

**Devices:** comma 3X, comma four and the original comma three. This version starts and runs on a parked comma 3X. *Nobody has tested it on a comma four or a comma three yet.*

**On an original comma three,** please test it parked first:

- **Install it only with Uninstall and the URL above.** Don't point an existing install at this branch over SSH: an older fork's own updater could write the comma 3X's startup files, and those brick a comma three.
- Expect a long first start on Wi-Fi and power. It updates the operating system and the panda firmware inside the comma.
- Before driving, check that it starts, shows the road camera, recognizes the vehicle and has no errors. Report what you see either way.
- The comma three support itself is sunnypilot's, and it's only days old. The panda firmware for it is rebuilt here with the Ram and Camry safety code, and hasn't run on a real comma three.

This is sunnypilot with longitudinal control added for these two cars. It isn't an official sunnypilot release, so report problems here and not to them. Built on [sunnypilot](https://github.com/sunnypilot/sunnypilot) and on the Ram HD longitudinal work by `tdb0021` ([tdb0021/sunnypilot](https://github.com/tdb0021/sunnypilot), branch `ram-hd-chronos`). MIT licensed, like openpilot.

**This build updates itself** when the comma is parked on Wi-Fi, and the new version starts at the next restart. The version you're on is shown in Settings → Software, with the build's code name (this one is **Green Goblin**). Check the place where you heard about this build before driving. If there's a STOP message, turn off **sunnypilot Longitudinal Control (Alpha)** while parked, and the car's own cruise takes over again.

The car is picked automatically from its fingerprint. If your Ram 1500 isn't recognized, please report that too, with a drive link if you can. Other cars run sunnypilot as it comes in the base.

## Ram 1500 features at a glance

| Feature | Where | Status |
|---|---|---|
| Gas and brake by sunnypilot: follows, stops behind traffic and goes again | Settings → Developer → sunnypilot Longitudinal Control (Alpha) | Driven on one truck |
| Four follow distances, set to match the truck's own cruise | Distance button on the wheel | Driven on one truck |
| Set speed, car ahead and follow bars on the truck's dash | Automatic | Driven on one truck |
| Stays stopped at a green light until the car ahead moves | Automatic | New, not road-tested |
| Brakes for light requests too at low speed behind a car, so it doesn't roll up too close | Automatic | New, not road-tested |
| Choose what happens after a stop with no car ahead: *Model* or *Wait for Me* | Settings → Cruise → Stop With No Car Ahead | *Model* is the default |
| Eases off for sharp curves | Automatic, from the base build | Can still cut inside on curves |
| U-Turn Steering Unavailable Fix, with an on-screen message for when steering comes back | Settings → Vehicle, off by default | Three full-lock turns without the fault |
| Truck's own emergency braking passed through | Automatic | Not proven in a real emergency |
| Hands control back to the truck if sunnypilot stops sending commands | Automatic | By design |
| Everything else in sunnypilot, such as choosing the driving model | Settings | From the base build |

The goal is to get this tested on enough trucks to propose it for official sunnypilot. That needs drives from different years and engines, so good drives matter as much as bad ones.

## Ram 1500 (DT, 2019-24): longitudinal control

Turn on **Settings → Developer → sunnypilot Longitudinal Control (Alpha)** (enable Developer settings first if the panel is hidden). On a comma four it's **Settings → developer → alpha longitudinal**.

**On a comma four,** the settings listed below under Cruise and Vehicle are in **Settings → driving**, as *stop, no car ahead* and *u-turn steering fix*. They appear once the truck has been recognized. Press and hold one to read what it does.

- **The truck's own emergency braking is passed through by design, but don't count on it.** It has only been checked against one recorded event, never in a real emergency with sunnypilot driving. If it fires, its brake command is meant to go straight through. Longitudinal control then switches off and waits for Resume, while steering stays on. If sunnypilot stops sending commands, control is handed back to the truck.
- **Dash:** the cluster shows the engaged state, set speed, a lead car and the follow bars.
- **Follow distance:** the wheel's distance button picks one of four gaps: Aggressive, Standard Close, Standard, Relaxed.
- **Stop With No Car Ahead** (Settings → Cruise): *Model* lets the driving model decide when to go at stop signs and lights; *Wait for Me* waits for you (Resume or gas) after every full stop with no car ahead.
- **The car ahead is tracked by the camera only.** The Ram's radar keeps its targets inside the windshield module (it never puts them on the bus), so sunnypilot can't use them. Watch closely when coming up on stopped traffic.
- **Green lights:** stopped behind a car, the truck stays stopped until that car moves, or you press the gas or Resume. *New. On its first road test it let go early after the car ahead had crept up and stopped again; that is fixed here, but the fix is not road-tested yet, so keep your foot ready.*
- **Rolling up behind a car:** below about 10 mph with a car ahead, the brakes now also come on for light requests. Before, the truck only coasted for those, and could stop about 9 feet behind a car instead of about 20. *New, not road-tested.*
- **Steering** first comes on when you pass about 33 mph, then works down to about 9 mph and comes back by itself above that.
- **U-Turn Steering Unavailable Fix (Ram 1500)** (Settings → Vehicle), *off by default*. On some trucks, pushing the wheel hard against full lock at low speed (a tight U-turn) makes the power steering set a fault: "Steering Assist Temporarily Unavailable", until the truck has been off for a while. With the setting on, sunnypilot stops asking for steering at that moment, which prevents the fault. The cost: steering then stays off until you pass about 33 mph. While steering is waiting for that speed the screen shows "Steering Off: Reach 33 mph to Enable", also at the start of a drive and after Reverse. Road-tested on one truck: three full-lock turns in one drive without that fault. Change it while parked; it applies at the next drive. Without the setting, avoid pushing the wheel hard against the end stop.
- Tested on a 5.7 Hemi eTorque truck. Other engines get the same torque map and may feel different. It isn't tuned above about 55 mph, so it may feel sluggish there, and it can sit or drift below your set speed even with no car ahead. Press the gas if it does.
- Ram 2500/3500 (HD) support comes from the base it was built on. It is untouched here and untested by us.

Known issues: **it can roll through or miss stop signs**, even large ones in plain view (seen at night), so be ready to brake at every one; it can cut to the inside of curves and cross the line, mostly in left curves; a lane change out of a merge lane that is ending can carry on across two lanes, so watch it and hold the lane yourself; if "Steering Assist Temporarily Unavailable" stays on after a full-lock turn (see the U-turn setting above), turn the truck off, unplug the comma, wait a minute and restart, and please report whether that cleared it.

## Toyota Camry 2018-20 (TSS-P, no DSU) with a SmartDSU / CAN filter

Only for Camrys with a radar CAN filter (a white or grey panda with SmartDSU firmware, or similar) that blocks the radar's 0x343. Without one, the Camry stays on its own cruise.

Opt in over SSH, with the car off:

```
touch /data/toyota_long_on     # longitudinal control (with the Longitudinal toggle on)
touch /data/toyota_radar_on    # optional: use the Camry radar's lead targets
touch /data/toyota_bsm_on      # optional: blind-spot polling for cars that only report it on request (or use the toggle under Settings, Vehicle)
```

Remove a file (`rm /data/toyota_long_on`) to switch that part off again.

- Brakes harder than it asks, to make up for Toyota cruise only delivering about 70% of a brake request, with a 0.8 s delay. Toyota's cruise still won't brake harder than about −2 m/s².
- Earlier, steadier braking for a car slowing ahead and for stops the model has planned (red lights, stop signs).
- Keeps braking for a slowing car if the radar loses it for a moment and the camera still sees it. Below about 34 mph it comes off the gas sooner when the car ahead slows. *New, not road-tested.*
- With the radar option on, eases off early for a car cutting in from the next lane. *New, barely tested.*
- **Holds your set speed on open road** above about 40 mph instead of drifting down with the driving model, and slows by itself for bends and off-ramps. *New, not road-tested: keep your foot over the brake on ramps.*
- Relaxed keeps a longer gap than Standard.
- Creeps up in queues, keeping the gap it pulled up with. If it stopped about 30-52 feet back behind a car, it closes up to about 20 feet at walking pace. Holds at a stop if you engage while stopped.
- **Below 28 mph with the Stalk** (Settings → Cruise): with the car's cruise at its 28 mph floor, stalk down sets sunnypilot's own speed below 28.
- Acceleration follows the car's Eco / Normal / Sport button. Normal is kept gentle so the engine doesn't rev high (*new, not road-tested*); use Sport or the gas pedal to merge.
- Turn on **Stop and Go Hack (Alpha)** under Settings → Vehicle (Toyota), or it waits for Resume after each stop.

Known issues: stops with no car ahead can end a few metres short of the line (the latest change targets this and is untested on the road); the model sometimes cuts tight corners and misses some red lights; after a hard Toyota pre-collision event, some SmartDSU firmware skips its heartbeat until the car is restarted (this build allows a 1 s gap).

## Reporting a drive

Your drives are what improves this, so please report anything odd. Good drives help too.

1. **When it happens, tap the bookmark on the comma's screen.** It marks that moment in the drive's log.
2. **Within 3 days,** open the drive in [comma connect](https://connect.comma.ai) (without comma prime it only keeps drives that long). Under **Files**, on the **All logs** line, press **upload ... logs**. The comma has to be on and on Wi-Fi. "All files" isn't needed.
3. Under **More info**, turn on **Preserved** (keeps the drive from being deleted, up to 10 without prime) and **Public access**.
4. **Copy the page's address and send it** with the [drive report form](https://github.com/ramdt-openpilot/openpilot/issues/new?template=drive_report.yml), or post it where you heard about this build. Say roughly when it happened and what you expected.

**Before you make a drive public:** anyone with the link can see its video, its GPS track (which can include your home) and the vehicle's VIN. The report form is public too. A copy is kept on the developer's PC for debugging; ask and it will be deleted. If you'd rather not share that, describe what happened without a link.

The car-specific code (braking, stops, creep, the dash) is what gets tuned from your drives. The driving model itself is comma's and is not retrained here.
