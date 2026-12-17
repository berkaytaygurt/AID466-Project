# Survey data format (codebook)

`analyze_survey.py` reads **one row per participant**. Rename the Google Forms export
columns to the names below (or build the CSV by hand). `<d>` is the distance of the clip,
written exactly as in the file names: `0.6`, `1.2`, `2.0` in round 1; for example `1.4`
and `1.2` in round 2. The script finds the conditions from the column names itself.

No names, e-mails, student numbers or IP addresses: use participant codes P01, P02, ...

## Per participant

| Column | Values | Notes |
|---|---|---|
| `participant` | P01, P02, ... | code only |
| `order` | e.g. `1.2-0.6-2.0` | order the clips were shown (6 orders, rotated) |
| `age` | number | optional |
| `gender` | text | optional |
| `robot_experience` | 1-5 | prior experience with robots |
| `device` | phone / computer / tablet | covariate in the proposal |
| `previous_participation` | 1 = took part before, 0 = no | pilot or round-1 participants -> excluded |
| `attention_ok` | 1 = passed, 0 = failed | failed -> excluded |
| `manip_correct` | 1 / 0 | ordered the clips correctly by distance at the end |
| `imagined_location` | text, e.g. hospital / other | context check |

## Per clip (repeat for every distance `<d>`)

| Column | Scale | Source |
|---|---|---|
| `gs_anxious_relaxed_<d>` | 1-5 | Godspeed perceived safety, 1 = anxious, 5 = relaxed |
| `gs_agitated_calm_<d>` | 1-5 | 1 = agitated, 5 = calm |
| `gs_quiescent_surprised_<d>` | 1-5 | 1 = quiescent, 5 = surprised; **reversed by default** so that higher = safer. If your form shows the anchors the other way round, run with `--reverse` (empty list) |
| `rosas_scary_<d>`, `rosas_strange_<d>`, `rosas_awkward_<d>`, `rosas_dangerous_<d>`, `rosas_awful_<d>`, `rosas_aggressive_<d>` | 1-9 | RoSAS discomfort |
| `comfort_<d>` | 1-7 | single comfort item |
| `appropriateness_<d>` | 1-5 | 1 much too close, 3 about right, 5 much too far (asked at the end) |
| `predictability_<d>` | 1-7 | optional |
| `intention_<d>` | 1-7 | optional, would use such a robot |
| `rank_<d>` | 1 = most preferred | final ranking |

Note: in the Godspeed questionnaire perceived safety is **section V** (I anthropomorphism,
II animacy, III likeability, IV perceived intelligence, V perceived safety). The proposal
calls it "Godspeed IV"; write "Godspeed V" in the report and slides.

## Testing without real data

```bash
python3 analysis/make_example_data.py --out /tmp/FAKE_round1.csv
python3 analysis/analyze_survey.py /tmp/FAKE_round1.csv --out /tmp/FAKE_results
```

The example data are random and must never be reported.
