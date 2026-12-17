# Cottonwood • Cliff audit

**Partial result.** Local arc requests stop at 8 m. The subsequent support fit remains broader. The published height grid has no enforced 8 m maximum radius. Do not treat the cliff boxes as evidence that the support was preserved. The shape at (304, −156) illustrates the difference.

## What moved

All distances are metres. A 2 m cell counts once if any of its four corners moves by more than half a metre.

| Comparison | Cells | Knots | Largest absolute change | E, N |
| --- | ---: | ---: | ---: | --- |
| Local arc edits vs survey | 42,331 | 12,587 | 5.150635 | −5108, −1378 |
| Previous support vs survey | 6,673,023 | 5,724,832 | 76.96069 | 304, −156 |
| Published support vs survey | 6,672,064 | 5,723,574 | 76.85791 | 304, −156 |
| Published vs previous support | 12,899 | 9,192 | 1.64331 | 424, 100 |

At the review point the authored lip is 3496.612 m. The old support was 3419.651 m and the new one is 3419.754 m. A rock panel reaches the original elevation at its anchor. The panel contributes no height to the support field. The package adds 129,241 material-rock rounded boxes on the scarp bands, using anchor role 2, flag 8, 4 m spacing and the same records for rendering and collision. The close view shows obvious overlapping columns. This is collision geometry for review. It is still visibly artificial.

The previous bake limited second differences without logging individual radii. The histogram below reconstructs three-point circumradii on that support. At each survey knot with an absolute second difference over 0.5 m, use the stronger axis from the authored profile. The right column counts only knots where a local treatment was actually applied. Bins include their lower boundary.

| Prior effective radius | All candidates | Edited subset |
| --- | ---: | ---: |
| Below 8 m | 0 | 0 |
| 8–16 m | 0 | 0 |
| 16–32 m | 2,260 | 1,416 |
| 32–64 m | 17,336 | 8,296 |
| 64–128 m | 204,756 | 67,369 |
| 128–256 m | 312,569 | 50,002 |
| 256 m or more | 340,535 | 46,195 |
| Total | 877,456 | 173,278 |

An 8 m circle with a horizontal 2 m chord bows by 62.75 mm at its midpoint. That section alone exceeds a 20 mm tolerance. Running the local edits alone yielded 991.50 mm maximum error on piste, 332.26 mm on other snow, 1,036.67 mm on rock and 787 new piste extrema. The accepted package retains the wider fit. Meeting both constraints literally at such sections requires a different representation, such as a finer authoring grid at steep changes. Extra render vertices alone do not change the comparison.

## Quarter-metre audit

All 1,677,803,521 sample positions include shared cell boundaries once. Each reference is bilinear interpolation of the final authored support before prefiltering. Absolute errors below are in mm. These measure interpolation error separately from the survey changes above.

| Domain | p99 | p99.9 | Max | New highs | New lows |
| --- | ---: | ---: | ---: | ---: | ---: |
| Piste | 11.55 | 13.27 | 18.695 | 0 | 0 |
| Other snow | 11.64 | 13.18 | 17.977 | 144 | 107 |
| Rock | 24.93 | 36.24 | 54.190 | 0 | 0 |

35 of 35 routes passed. Maximum rise on Sunday Drive 3.740 cm, Vespers 0 cm and North Light 1.413 cm. The steepest 50 m sections on Vespers and North Light were 40.95° and 38.83° respectively. Largest measured triangle gap in the adaptive near mesh was 4.670 mm.

## Original rib and extrema review

Holding the deterministic anchor stream, lift axes and piste exclusions fixed, replayed the unfilleted field and archived second package. The only changed input to the membership test was the local spline gradient. The test keeps an anchor if its gradient magnitude is at least `0.88 + 0.36 * Random(key + 1)`. A companion follows its parent. Counts below include companions.

- 144,647 original ribs. 89,130 stable IDs retained, 55,517 lost at the slope test after smoothing, 23,927 newly admitted, 113,057 in the second package. Net change −31,590. Zero removed by exposure masks, merging, additional exclusion filters or ID reassignment.
- The latest package has 113,079 ordinary ribs and 129,241 cliff panels, for 242,320 total rocks. The new panels are separate from the historical discrepancy.

| Off-piste extrema | Count | p99 absolute mm | Max absolute mm |
| --- | ---: | ---: | ---: |
| Previous highs | 142 | 11.941 | 13.084 |
| Previous lows | 107 | 11.593 | 11.736 |
| Previous combined | 249 | 11.689 | 13.084 |
| Published combined | 251 | 12.086 | 13.908 |

All deviations at these extrema meet the 20 mm criterion. The historical control field and extrema table are archived separately from the live bake.
