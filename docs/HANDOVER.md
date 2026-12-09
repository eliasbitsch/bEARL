# Handover

**Date:** 9 Dec 2026 · **Branch:** main · **Status:** half done. The paper is at exactly 3 pages with VGGT-Long, MASt3R-SLAM and GLIM; ORB-SLAM3 (Jiayi) is in progress.

## Done (6 Dec)
- PR #3 (Viktoriia, MASt3R-SLAM) merged; Viktoriia is owner of `mast3r_slam` in `team.yaml`. Her runs come from Elias's cluster runs (agreed, without the cluster MASt3R-SLAM is not feasible).
- MASt3R-SLAM results in RQ1-RQ3 checked against the logs of all 5 runs (loss at 12.0 s, relocalisation mode 96 % of dark / 40 of 84 lit s, scale 1.7).
- Paper cut to exactly 3 pages; empty 5th map slot removed, map figure height 1.05 in.
- Decided: the VGGT-Long "lit frames only" variant stays a one-run diagnostic sentence in RQ2, not a separate system.
- Philip pushed `results/glim/Dynamic01/run_00/map.ply` and `map.dense.ply` (b986fb8, 6 Dec).
- Team board: https://claude.ai/artifact/7Lp38rUDHTqqc8PqAX9rRq (public; source `C:\Users\BitschE\projekte\bearl-board\index.html`, not in git). Drag and drop is saved per browser only.

## Open
- [ ] Regenerate figures so the GLIM panel in Fig. 1 replaces "pending"; check the paper is still 3 pages. Then mark Philip's board card done.
- [ ] Jiayi: ORB-SLAM3 entry in `team.yaml`, 5 runs on D/S/V, `paper/members/zhou.tex` (about 150 to 250 words; fits only if the map figure goes).
- [ ] When ORB-SLAM3 is in: drop the map figure (F-scores stay in the table), abstract and conclusion with ORB-SLAM3, final pass over `notebooks/story.py`.
- [ ] Slides (8 to 10 min), everyone reads the paper, Moodle upload (paper PDF + repo link) by 21 Jan midnight (presumed last EARL date).

## Traps
- Removing a figure element or adding a line can push the PDF to 4 pages; always check the page count in `paper/main.log` after `latexmk`.
- ADA portal returned "Home Directory Not Found" on 6 Dec; optional extra lit-only runs are blocked until it works.
- PSNR is not used on purpose (`docs/PLAN.md`); maps are scored with F-score at 10 cm.

## Next step
```bash
cd C:/git/FH/bEARL
.venv/Scripts/python.exe tools/write_paper_figures.py
cd paper && latexmk -pdf main.tex
```
