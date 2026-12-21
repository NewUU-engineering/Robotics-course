# Defense material — weeks 12 to 15

| File | What |
|---|---|
| **`defense_booklet_weeks13-15.pdf`** | questions the professor may ask, each with a short answer to say first: Kalman filter (what it solves, linear gain, P, F, ±2√S, P/K plots, best method and best way, one pass by hand), move to pose, pure pursuit, mapping, the blocks, a formula sheet, numbers and one-minute talks |
| `../13_Move-to-pose+Obstacle_avoidance/Lab13/lab13_visual_explanation.pdf` | Lab 13 step by step: blocks, Kalman filter, stability, tests, robot |
| `../14_Pure_pursuit_control/Lab14/lab14_visual_explanation.pdf` | Lab 14 step by step: blocks, arc, damping, `L_d`, comparison, robot |
| `../15_Mapping/Lab15/lab15_visual_explanation.pdf` | Lab 15 step by step: lidar in blocks, scan and map, occupancy grid, robot |
| `../12_Kalman_filtering/Lab12/lab12_visual_explanation.pdf` | Lab 12 step by step: filter, Q/R/P0, block program, the seven real drives, T1–T5, answers to the questions |
| `lab12_defense_notes.pdf` | Lab 12: two-minute talk with page numbers, numbers to remember, likely questions |
| `scripts/` | the generators of the programs, notebooks and PDFs |

The numbers of Labs 13–15 come from the TRIK Studio 2D model (`sim_logs/` of each lab) and the executed notebooks. The real drives of
these labs are still to be done; each lab's README has the steps and a checklist.

## Rebuilding

Not needed for the labs, only after a change. Python 3 with `matplotlib`, `numpy`, `pandas`, `nbformat`, `nbconvert`, `ipykernel`, and
Node.js with Playwright (Chromium) for the PDFs:

```
cd Defense/scripts
python3 make_programs.py  # → the .qrs programs of Labs 13–15 from the professor's files
python3 run_sims.py       # → sim_logs/, needs an installed TRIK Studio
python3 make_notebooks.py # → the three notebooks
python3 lab12_pdf.py      # → Lab12/lab12_visual_explanation.pdf and Defense/lab12_defense_notes.pdf
python3 lab13_pdf.py      # → Lab13/lab13_visual_explanation.pdf
python3 lab14_pdf.py      # → Lab14/lab14_visual_explanation.pdf
python3 lab15_pdf.py      # → Lab15/lab15_visual_explanation.pdf
python3 booklet_pdf.py    # → Defense/defense_booklet_weeks13-15.pdf
```

The PDFs read their figures from the executed notebooks and the code from the `.qrs` files, so build in this order. An optional argument
saves the intermediate HTML (`python3 booklet_pdf.py booklet.html`). The scripts print `OVERFLOW` if a page is taller than A4.

Block icons in the PDFs: TRIK Studio, T. Yanchuk, CC BY 4.0.
