import sys, math
sys.path.insert(0, str(__import__('pathlib').Path(__file__).resolve().parents[3]))
from hoptools.telemetry import load_file
for path in sys.argv[1:]:
    R = load_file(path).rows
    home = [d for d in R if int(d['pilot_flags']) & 8192]
    t_home_end = (home[-1]['t_ms'] if home else 0) / 1000
    # first arm motion after homing
    arm0 = next((d for d in R if d['t_ms']/1000 > t_home_end + .02 and abs(d['arm_l'] - R[len(home)]['arm_l']) > .02), None)
    bal = [d for d in R if d['state'] == 2]
    t_bal = bal[0]['t_ms']/1000
    cap = bal[0]
    # settle: first time after balancing that |err|<1 and |wheel|<0.5 for 1 s
    settle = None
    for i, d in enumerate(bal):
        win = [x for x in bal[i:] if x['t_ms'] - d['t_ms'] <= 1000]
        if win[-1]['t_ms'] - d['t_ms'] >= 980 and all(abs(x['angle_err']) < 1 and abs(x['bl_vel']) < .5 and abs(x['br_vel']) < .5 for x in win):
            settle = (d['t_ms'] - cap['t_ms'])/1000; break
    first3 = [d for d in bal if d['t_ms'] - cap['t_ms'] <= 3000]
    tip = [d for d in R if d['state'] == 1]
    print(f"{path.split('/')[-2] if 'output' in path else path.split('/')[-1]}: homing {t_home_end:.2f}s, arms move at {arm0['t_ms']/1000 if arm0 else float('nan'):.2f}s, "
          f"balancing at {t_bal:.2f}s (capture {cap['roll']:.1f} deg), settled {settle}s after; first 3 s: max|err| {max(abs(d['angle_err']) for d in first3):.2f} deg, "
          f"max|wheel| {max(max(abs(d['bl_vel']),abs(d['br_vel'])) for d in first3):.1f} rad/s, max drift {max(abs(d['meas_drift']) for d in first3):.2f} rad; tip max rate {max(abs(d['roll_rate']) for d in tip):.0f} deg/s")
