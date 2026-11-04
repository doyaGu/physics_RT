# Verification

The current branch preserves the accepted host force and hull-input behavior,
uses IVP revision `c13d969`, and separates state access from optional diagnostics.

Local checks passed for all three configurations:

| Configuration | Checks passed |
| --- | ---: |
| Extended arithmetic, diagnostic build | 118 / 118 |
| Extended arithmetic, release build | 11 / 11 |
| Ordinary arithmetic, release build | 11 / 11 |

The diagnostic suite includes 107 original-image comparisons and 11 IVP core
checks. Release exports were independently inspected: four entries, no internal
diagnostic exports and the versioned state interface present.

The release image completed a 35-record runtime survey: 31 finishing original
A/B repetitions and their candidate observations matched exactly over 969684
frames. Finish frames, complete lengths, input, delta time, position, linear and
angular velocity, speed and events all matched. Internal diagnostics were off;
no warmup, hidden overlay or altered mod settings were used.

HS09, HS13, one SR03 input and SR08 did not finish with the original image. They
remain unqualified observations, with no candidate result claimed for them.
The tested routes do not establish every SDK behavior.

The release image hash is
`82AC9BA914D95295FD2743FE6C3173390E40C0BBE03EABFAABC8AC21A70570D3`.
All 207 restoration entries were independently checked after the survey and the
temporary project was removed. The [dated summary](verification-2026-11-04.json)
records input and image hashes, per-record results and external evidence receipts.
Installation paths and complete observation data remain with the external tools.
