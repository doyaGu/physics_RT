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

Complete runtime verification of the release image is in progress. Its results
will record the frozen candidate hash, finishing reference repetitions, complete
trajectory and event comparisons, and verified restoration of the installed
runtime. Earlier runtime evidence belongs to the previously accepted branch and
the external observation tools; it is not a result for this release image.
