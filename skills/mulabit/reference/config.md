# TOML configuration (`mulabit --config f.toml`)

Unknown keys are an error (`FEHLER: Konfiguration ...: TOML parse error`),
missing keys keep the default. The effective values are echoed in the
result JSON under `input.parameters`. Full table with origins:
`docs/PARAMETERS.md`.

```toml
[model]
altitude_m   = 0.0         # m, ISA density at this altitude (0 -> 1.225 kg/m^3)
# rho_override = 1.2    # kg/m^3, fixed density instead of ISA
g            = 9.80665     # m/s^2
xi_np        = 0.26        # profile neutral point (chord fraction) if MLTH has no word 2
cm_np        = -0.10       # profile cm in the neutral-point case

[model.connector]          # rigid connector "laminate 21" at shell thickness jumps
d_mm = 1.0
ds_mm = 0.5
g = 1e8                    # N/cm^2
e = 1000.0                 # N/cm^2
sigma_adm = 1000.0         # N/cm^2
tau_adm = 1e8              # N/cm^2

[regulation]
profile = "auto"           # "auto" (LAKO end mark 997/998 decides) | "lfs" | "lfsm"

[num]
strip_step = 0.02          # m, strip integration step
# smp_y_min, spruk_eps, station_eps, sec_degenerate_eps, sec_jump_eps,
# sec_prof_close_eps, sec_prof_angle_tol, sec_prof_angle_switch,
# sec_cos_hi, sec_cos_lo, sec_ratio_start, sec_fibre_kink_tol

[strength]
j      = 1.5               # safety factor, > 0 (ultimate = j * limit)
margin = "rf"              # "rf" -> RF = 1/(j J); "mos" -> MoS = RF - 1
```

Typical files:

- altitude case: `[model] altitude_m = 1500.0` (rho 1.0581; tested: LEGACY
  root MB 28674 N m, min MoS 0.528 with `margin = "mos"`).
- old decks with factored allowables: `[strength] j = 1.0`.
