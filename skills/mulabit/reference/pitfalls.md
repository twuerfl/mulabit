# Pitfalls

## `.dat` text format

- **Encoding / line ends.** The card format is CP850 + CRLF.
  MULABIT also reads LF and UTF-8 (a valid UTF-8 file is taken as UTF-8),
  but the input echo expects CP850/CRLF. When
  editing an existing deck keep its bytes: use Python with
  `open(p, "rb")` / `bytes.replace`, or `iconv -f cp850` only for viewing.
  Do not let an editor convert umlauts or line endings. JSON input chooses
  via `"encoding"` (`cp850`|`utf-8`) and `"line_ending"` (`crlf`|`lf`).
- **Fixed columns.** Card name 1-4; titles in fixed columns (UMR 5-20, LAST
  5-30 with n starting in column 31, SCHI name 6-40 with data from 41,
  RULA 6-40/41, PROF line number 7-8 and data from 9). A shifted LAST title
  makes the number field wrong. UMR with column 21 blank = title only (the
  geometry lines then become `WRONG LINE`). LAST with column 31 blank reuses
  n and V of the previous set (warning).
- **DLFF double blank ends a set.** `0.217 3.613 0    0.479 1.206` reads
  only 3 words; MULABIT reports a
  warning `ignored_numbers` ("Datensatz durch Doppelblank beendet, N
  weitere Zahlen der Zeile ... ignoriert") when no further set reads them.
  Real case (fixed): set 3 of both LADA cards in an earlier
  `examples/legacy/LEGACY.DAT` was read as `0.217 3.613 0` (t_mL, F_L,
  dx_NR, dalpha_H lost); with single blanks the tail-corrected load cases
  20-21 changed (n 1.288 -> 1.269) and the aircraft neutral point 50.3 ->
  45.3 % MAC, the RF did not. Use single blanks inside a set; use the
  double blank only on purpose (before `F`, before ` N`, between sets).
  Check: `mulabit convert deck.dat` and read back the values.
- **Continuation `F`.** A word with `F` continues the set in column 1 of the
  next line (`LADA 861.8 771.8 F`). A `C` comment line directly after such a
  line is read as data: `comment_as_continuation` + `invalid_character`
  (DLFF ERROR) and the card is aborted; all following load cases are
  skipped. Put comments before the card, never inside a continuation.
- Only `0123456789.,+-F` and blanks are allowed in data sets; a `-`
  anywhere in a word negates it.

## Semantics

- **Card order is a state machine.** A LAST uses the latest LADA and the
  distributions solved by the latest MLTH; ALS after ALA is rejected; a new
  UMR resets numbering and envelopes; later LADA cards only change masses
  and tail data (stations and shear-centre line come from the first). STRT
  sections use the envelope of all load cases computed so far, so put STRT
  after all LAST cards. JSON steps follow the same order.
- **Distribution numbers.** No. 1 is the program's basic distribution (NP
  case). First ALS = 2. The roll distribution is inserted automatically
  before the first ALA. LAST lists the numbers to superpose (always include
  the twist distribution).
- **kgf (kp) vs N.** SCHI moduli/allowables are kgf/cm^2 unless the first
  SCHI card ends with `  N` (JSON `forces_in_newton: true` on the first
  material). RULA forces are kgf / kgf m unless the first RULA has `  N`
  (`geometry.forces_in_newton`). 1 kgf = 9.80665 N. Output is always N.
- **Units per field.** Lengths m (cross-section offsets cm, layer
  thickness mm, profile/chord positions %), masses kg, speeds km/h EAS,
  angles deg (MLTH lift slope per rad, `c` = half of dca/dalpha, e.g.
  0.97 pi = 3.047), density g/cm^3.
- **xi_NP.** MLTH word 2 overrides `[model] xi_np` (default 0.26) for the
  following load cases; every MLTH resets it.
- **LFS / LFSM / LAKO** are German sailplane (1966) and motor-glider (1973)
  regulations (V-n envelope, gusts). They are wrong for powered aircraft:
  write explicit LAST load cases from CS/FAR-23 (see LEGACY.DAT and
  `examples/legacy/SOURCES.md`). `[regulation] profile` only selects
  between these sailplane profiles.
- **Alpha-distribution limit.** At most 15 distributions per planform
  (counting no. 1 and the roll distribution);
  MULABIT warns from the 16th and rejects cards beyond 20. Split into
  UMR/UMRA blocks (LEGACY_HLW: 11 + 6 ALS).
- **BIEG** needs a computed cross section at every LADA station from the
  root (else `missing_station` / `STUETZSTELLE FEHLT`) -> put STRT
  positions at all stations (0.001, 0.201, ...). BIEG after RULA (fuselage)
  is rejected.
- **STRT positions** map to the next lower LADA station (y_k <= y); 0.001
  is used to land on 0 robustly. Last value negative = summaries (mass).
- **Utilization vs margin.** J (listing `MAXIMUM SAFETY FACTOR`) is
  stress/allowable at LIMIT load, larger = worse. RF = 1/(j J), MoS = RF-1.
  Old decks whose SCHI allowables already contain the safety factor: run
  with `[strength] j = 1.0`. Segments without allowables count in
  `segments_without_allowables` and give J = 0 (RF `null`) -- not "safe".
- **Air density.** Default ISA 1.225 kg/m^3; another value with
  `[model] altitude_m` or `rho_override`.
- **Exit code 3 = errors, but complete output.** Card errors give exit
  code 3 (warnings exit 0 unless `--strict` -> 4); the result is still
  written. Do not treat 3 as a crash, and do not ignore it either: the
  rejected cards are in `diagnostics` / on stderr.
- **Masses in results** include ballast (`mass_kg` = G_ges + BALL for
  ballast marker 1); the NP case has `kind: neutral_point` and is load
  case 1 of each UMR block.

## Confidentiality

Decks and projects of the user are confidential unless they say otherwise: do
not name them in public files, publish them, upload them to external services
or copy them into other repositories. The files under `examples/` are public
(sources in the `SOURCES.md` next to them).
