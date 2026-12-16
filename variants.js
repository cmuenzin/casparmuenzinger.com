// Layout variants for testing, chosen in the URL. Add ?lab to show a panel.
//   name     header (name only in the header) | both | hero (name only in the hero)
//   nav      reveal (shows when scrolling up) | static (leaves with the hero) | sticky
//   layout   center | left | grid
//   preview  cards | off | frames (embeds the page where the site allows it)
//   smooth   subtle | light | off | default (Lenis smooth wheel scrolling;
//            touch and reduced motion stay native)
// The first option of each is the site's default.

(() => {
  const q = new URLSearchParams(location.search);
  const OPTIONS = {
    name: ["header", "both", "hero"],
    nav: ["reveal", "static", "sticky"],
    layout: ["center", "left", "grid"],
    preview: ["cards", "off", "frames"],
    smooth: ["subtle", "light", "off", "default"],
  };
  const LABELS = {
    name: { label: "Name", both: "Both", header: "Header only", hero: "Hero only" },
    nav: { label: "Header", static: "Static", sticky: "Sticky", reveal: "On scroll up" },
    layout: { label: "Sections", left: "Left", center: "Centered", grid: "Grid" },
    preview: { label: "Previews", off: "Off", cards: "Cards", frames: "Frames" },
    smooth: { label: "Smooth", subtle: "Subtle", light: "Light", off: "Off", default: "Lenis default" },
  };
  const v = {};
  for (const [k, opts] of Object.entries(OPTIONS)) v[k] = opts.includes(q.get(k)) ? q.get(k) : opts[0];
  const root = document.documentElement;
  for (const [k, val] of Object.entries(v)) root.classList.add(`v-${k}-${val}`);

  // ---------- name ----------
  if (v.name === "header") document.querySelector(".hero h1")?.classList.add("sr-only");

  // ---------- header ----------
  const nav = document.querySelector(".site-nav");
  if (nav && v.nav !== "static") {
    let last = scrollY;
    const update = () => {
      const y = scrollY;
      nav.classList.toggle("is-solid", y > 24);
      if (v.nav === "reveal") {
        if (y < 80 || y < last - 4) nav.classList.remove("is-hidden");
        else if (y > last + 4) nav.classList.add("is-hidden");
      }
      last = y;
    };
    addEventListener("scroll", update, { passive: true });
    update();
  }

  // ---------- smooth scrolling ----------
  // Lenis eases mouse-wheel scrolling; it scrolls the page natively, so sticky
  // parts keep working. lerp is the share of the remaining distance covered per
  // frame: higher stops sooner. Subtle runs out 25 % sooner than light.
  // Touch scrolling and reduced motion stay native.
  const LERP = { subtle: 0.21, light: 0.16, default: 0.1 };
  if (v.smooth !== "off") {
    const s = document.createElement("script");
    s.src = "vendor/lenis/lenis.min.js";
    s.onload = () => {
      window.lenis = new window.Lenis({ lerp: LERP[v.smooth], anchors: true, autoRaf: true });
    };
    document.head.append(s);
  }

  // ---------- previews ----------
  const PREVIEWS = {
    msc: {
      url: "https://www.b-it-center.de/study-programs/autonomous-systems/", frame: true,
      title: "M.Sc. Autonomous Systems",
      text: "Master's programme at Hochschule Bonn-Rhein-Sieg, taught at the b-it center in Sankt Augustin.",
    },
    bitbots: {
      url: "https://github.com/b-it-bots", frame: false,
      title: "b-it-bots",
      text: "The university's robotics team. Service robots for home environments in RoboCup@Home.",
    },
    deloitte: {
      url: "https://www.deloitte.com/de/de.html", frame: false,
      title: "Deloitte Germany",
      text: "Working student. Tooling for EU AI Act risk assessments of AI use cases.",
    },
    zentras: {
      url: "https://zentras-systems.com/", frame: true,
      title: "Zentras",
      text: "Live documentation for interventional neuroradiology, in clinical use at Charité Berlin and University Hospital Cologne.",
    },
    "train-rescheduling-sim": {
      url: "https://github.com/cmuenzin/train-rescheduling-sim", frame: false,
      title: "train-rescheduling-sim",
      text: "Bachelor thesis on the train rescheduling problem: heuristics, MILP and RL for dispatching on a simulated single-track bottleneck.",
    },
    "traffic-sign-recognition": {
      url: "https://github.com/cmuenzin/traffic-sign-recognition", frame: false,
      title: "traffic-sign-recognition",
      text: "Full pipeline for the GTSRB benchmark: YOLOv8 detection, CNN classification and a Streamlit demo.",
    },
    "hydraulic-condition-monitoring": {
      url: "https://github.com/cmuenzin/hydraulic-condition-monitoring", frame: false,
      title: "hydraulic-condition-monitoring",
      text: "Predictive maintenance groundwork: feature engineering on the UCI hydraulic condition-monitoring dataset.",
    },
    "fma-clustering": {
      url: "https://github.com/cmuenzin/fma-clustering", frame: false,
      title: "fma-clustering",
      text: "Unsupervised clustering of Free Music Archive songs by audio features, aimed at playlist suggestions.",
    },
  };
  const canHover = matchMedia("(hover: hover) and (pointer: fine)").matches;
  if (v.preview !== "off" && canHover) {
    const card = document.createElement("div");
    card.className = "preview";
    card.setAttribute("aria-hidden", "true");
    document.body.append(card);
    const frames = {};   // created on first hover, kept afterwards
    let hideTimer = 0;

    const show = (a) => {
      const p = PREVIEWS[a.dataset.preview];
      if (!p) return;
      clearTimeout(hideTimer);
      const host = new URL(p.url).host.replace(/^www\./, "");
      card.replaceChildren();
      const useFrame = v.preview === "frames" && p.frame;
      if (useFrame) {
        if (!frames[a.dataset.preview]) {
          const f = document.createElement("iframe");
          f.src = p.url;
          f.title = p.title;
          f.tabIndex = -1;
          f.setAttribute("sandbox", "allow-scripts allow-same-origin");
          f.referrerPolicy = "no-referrer";
          frames[a.dataset.preview] = f;
        }
        const win = document.createElement("div");
        win.className = "preview-frame";
        win.append(frames[a.dataset.preview]);
        card.append(win);
      }
      const meta = document.createElement("div");
      meta.className = "preview-meta";
      const h = document.createElement("span");
      h.className = "preview-host";
      h.textContent = host;
      const t = document.createElement("strong");
      t.textContent = p.title;
      meta.append(h, t);
      if (!useFrame) {
        const d = document.createElement("p");
        d.textContent = p.text;
        meta.append(d);
      }
      card.append(meta);
      card.classList.toggle("has-frame", useFrame);

      // beside the text block on the right where there is room, level with the
      // link, so it covers nothing; otherwise below the link
      const r = a.getBoundingClientRect();
      card.classList.add("is-open");
      const w = card.offsetWidth, hgt = card.offsetHeight;
      const block = a.closest(".about, .section-body");
      const side = block ? block.getBoundingClientRect().right + 40 : Infinity;
      let x, y;
      if (side + w <= innerWidth - 24) {
        x = side;
        y = Math.min(Math.max(12, r.top - 8), innerHeight - hgt - 12);
      } else {
        x = Math.max(16, Math.min(r.left, innerWidth - w - 16));
        y = r.bottom + 10;
        if (y + hgt > innerHeight - 12) y = r.top - hgt - 10;
      }
      card.style.transform = `translate(${x}px, ${y}px)`;
    };
    const hide = () => { hideTimer = setTimeout(() => card.classList.remove("is-open"), 80); };

    // open only when the mouse itself moves onto a link and rests there a moment,
    // not when the page scrolls under a resting mouse
    let lastScroll = -1e9, pending = 0;
    addEventListener("scroll", () => {
      lastScroll = performance.now();
      clearTimeout(pending);
      card.classList.remove("is-open");
    }, { passive: true });
    for (const a of document.querySelectorAll("a[data-preview]")) {
      a.addEventListener("pointermove", () => {
        if (card.classList.contains("is-open") && card.dataset.for === a.dataset.preview) return;
        if (performance.now() - lastScroll < 400) return;
        clearTimeout(pending);
        pending = setTimeout(() => {
          if (a.matches(":hover")) { show(a); card.dataset.for = a.dataset.preview; }
        }, 220);
      });
      a.addEventListener("mouseleave", () => { clearTimeout(pending); hide(); });
      a.addEventListener("focus", () => { show(a); card.dataset.for = a.dataset.preview; });
      a.addEventListener("blur", hide);
    }
  }

  // ---------- panel ----------
  if (q.has("lab")) {
    const bar = document.createElement("nav");
    bar.className = "variant-bar";
    bar.setAttribute("aria-label", "Variants");
    for (const [k, opts] of Object.entries(OPTIONS)) {
      const row = document.createElement("div");
      const lab = document.createElement("span");
      lab.textContent = LABELS[k].label;
      row.append(lab);
      for (const o of opts) {
        const p = new URLSearchParams(q);
        p.set(k, o);
        const a = document.createElement("a");
        a.href = "?" + p.toString() + location.hash;
        a.textContent = LABELS[k][o];
        if (v[k] === o) a.setAttribute("aria-current", "true");
        row.append(a);
      }
      bar.append(row);
    }
    document.body.append(bar);
  }
})();
