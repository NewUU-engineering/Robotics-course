# Defense material — weeks 13 and 14

| File | What |
|---|---|
| `defense_booklet_weeks13-14.pdf` | questions the professor may ask, each with a short answer to say first and the details: Kalman filter (what it solves, linear gain, our EKF, P, F, ±2√S, the P/K plots, best method / best way, a worked step), move to pose, pure pursuit, the block code, a formula sheet and the numbers to remember |
| `../12_Kalman_filtering/Lab12/lab12_visual_explanation.pdf` | Lab 12 step by step: filter, Q/R/P0, block program, the seven real drives, T1–T5, answers to the questions |
| `lab12_defense_notes.pdf` | Lab 12: two-minute talk with page numbers, numbers to remember, likely questions |
| `../13_Move-to-pose+Obstacle_avoidance/Lab13/lab13_visual_explanation.pdf` | Lab 13 step by step: block program, EKF, move-to-pose law, stability, tests, Kalman plots |
| `../14_Pure_pursuit_control/Lab14/lab14_visual_explanation.pdf` | Lab 14 step by step: block program, lookahead search, pure pursuit law, damping, `L_d` sweep, comparison, Kalman plots |
| `scripts/` | the generators of the PDFs |

All numbers come from the block programs run in the TRIK Studio 2D model (`sim_logs/` of each lab) and from the
executed notebooks. The real-robot sections are filled once the real logs are added (see each lab's README).

## Rebuilding the PDFs

Needs Python 3 with `matplotlib`, `numpy`, `pandas`, `nbformat`, and Node.js with Playwright (Chromium):

```
cd Defense/scripts
python3 lab12_pdf.py      # → Lab12/lab12_visual_explanation.pdf and Defense/lab12_defense_notes.pdf
python3 lab13_pdf.py      # → Lab13/lab13_visual_explanation.pdf
python3 lab14_pdf.py      # → Lab14/lab14_visual_explanation.pdf
python3 booklet_pdf.py    # → Defense/defense_booklet_weeks13-14.pdf
```

Each script reads the figures from the executed notebooks (`Lab13_move_to_pose.ipynb`, `Lab14_pure_pursuit.ipynb`),
so run the notebooks first after changing a log. An optional argument saves the intermediate HTML
(`python3 booklet_pdf.py booklet.html`). The script prints `OVERFLOW` if a page's content is taller than A4.
