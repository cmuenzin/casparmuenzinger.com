# casparmuenzinger.com

Personal website of Caspar Münzinger. Plain HTML, CSS and JavaScript, no build step.

- `index.html`: hero, about, projects
- `cv.html`: CV
- `hero3d.js`: the hero, a robot exploring an apartment as a point cloud (three.js, WebGL 2)
- `hero.js`: canvas fallback for browsers without WebGL 2
- `lab/`: hero variants to compare, settings in the URL
- `vendor/`: three.js and three-mesh-bvh, minified (MIT)
- `assets/`: portrait, social preview image, favicon, fonts

Run locally with any static server, for example `python -m http.server`.

Deployed to GitHub Pages by the workflow `Deploy to GitHub Pages`, which runs only when started by hand. Pushing to `main` does not change the live site.

Source Sans 3 is self-hosted under the SIL Open Font License 1.1.
