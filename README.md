# 07 Website (draft 12/15/2026)

GitHub Pages site for the ENGR 1050 final project (due Thu Dec 17). Plain HTML and CSS, no build step (`.nojekyll` keeps GitHub from running Jekyll).

| File | Rubric page |
| --- | --- |
| `index.html` | 1. Overview: goals and what was achieved (two bullets each) |
| `components.html` | 2. Demonstration of components: each component, its code, images/videos |
| `demo.html` | 3. Final demo: how it works, the games, results, lessons, links to all the code |
| `code/pico/` | Snapshot of the Pico code (CODE_VERSION 2026-12-15h) + `taught.json`. Re-copy from `03 Code/pico/` if the code changes |
| `assets/img/` | Photos of the arm and boards, a frame from the copycat video, the Thonny log, and the two Adafruit servo photos (credited on the page) |
| `assets/video/` | The three game videos (H.264 MP4, converted from the phone .MOV files) |

## To finish
1. Every dashed box on the pages says what photo or video goes there and its file name. Replace the box with
   `<figure><img src="assets/img/NAME.jpg" alt="what it shows"><figcaption>...</figcaption></figure>`
   or `<figure><video controls src="assets/video/NAME.mp4"></video></figure>`.
   Keep each video under ~50 MB (GitHub rejects files over 100 MB), or upload to YouTube (unlisted) and paste its embed `<iframe>`.
2. Fill the `TODO` cells in the Results table on `demo.html` (from `presses.csv` on the Pico).
3. Preview locally: `python3 -m http.server 8050 --directory "07 Website"` from the project folder, then open http://127.0.0.1:8050.
4. Publish: new GitHub repo, push this folder's contents to its root, Settings → Pages → deploy from the main branch, root. Check the link in a private window, then submit it on Canvas. (Ask Claude for the git steps.)

The code excerpts on the pages were copied from `03 Code/pico/` on 12/15; if a function changes, update its excerpt too.
