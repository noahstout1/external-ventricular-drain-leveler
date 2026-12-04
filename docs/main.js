// EVD Leveler site: leveling simulator + image lightbox.
(function () {
  "use strict";

  // ------------------------------------------------------------------
  // Simulator: a simplified copy of the pole node's control loop.
  // Real values: TRIGGER 1.5 cm, PERSIST 5 s, GAIN 0.9, TARGET 0.5 cm,
  // MAX_ITERATIONS 4. Times are sped up ~3x so it's watchable.
  // ------------------------------------------------------------------
  var PA_PER_CM = 0.118, TRIGGER = 1.5, TARGET = 0.5, GAIN = 0.9, MAX_IT = 4;
  var PERSIST_S = 5 / 3, SETTLE_S = 0.7, SPEED_CM_S = 5;
  var K = 6;                      // svg px per cm
  var $ = function (id) { return document.getElementById(id); };
  var slider = $("headSlider");
  if (!slider) return;

  var head = 0, drain = 0, state = "watch", tState = 0, target = 0, it = 0;
  var noise = 0, lastT = performance.now();

  function err() { return drain - head + noise; }           // + = drain above tragus

  function setLamp(c, txt) {
    var l = $("lamp");
    if (l.dataset.c !== c) l.dataset.c = c;
    $("lamp-txt").textContent = txt;
  }

  function step(now) {
    var dt = Math.min(0.05, (now - lastT) / 1000);
    lastT = now;
    noise += ((Math.random() - 0.5) * 0.04 - noise * 0.1);  // small sensor jitter
    var e = err(), ae = Math.abs(e);
    tState += dt;

    switch (state) {
      case "watch":
        if (ae > TRIGGER) { state = "confirm"; tState = 0; it = 0; }
        break;
      case "confirm":
        if (ae <= TRIGGER) { state = "watch"; }
        else if (tState >= PERSIST_S) { target = drain - GAIN * e; it = 1; state = "move"; }
        break;
      case "move":
        var d = target - drain, s = SPEED_CM_S * dt;
        if (Math.abs(d) <= s) { drain = target; state = "settle"; tState = 0; }
        else drain += Math.sign(d) * s;
        break;
      case "settle":
        if (tState >= SETTLE_S) {
          if (ae <= TARGET || it >= MAX_IT) { state = "watch"; }
          else { target = drain - GAIN * e; it++; state = "move"; }
        }
        break;
    }

    // light colour, same priority as lightColorNow() in the firmware
    if (state === "move" || state === "settle") setLamp("yellow", "Moving the drain");
    else if (ae > TRIGGER) setLamp("red", "Out of level");
    else setLamp("green", "Level");

    render(e);
    requestAnimationFrame(step);
  }

  // Signed number without "-0.0"
  function fmt(v, d) {
    var s = Math.abs(v).toFixed(d);
    if (parseFloat(s) === 0) return s;
    return (v > 0 ? "+" : "−") + s;
  }

  function render(e) {
    var yT = 198 - head * K, yD = 198 - drain * K;
    $("head").setAttribute("transform", "translate(0," + (-head * K).toFixed(2) + ")");
    $("drain").setAttribute("transform", "translate(0," + (20 - drain * K).toFixed(2) + ")");
    ["l-tragus"].forEach(function (id) { $(id).setAttribute("y1", yT); $(id).setAttribute("y2", yT); });
    $("l-drain").setAttribute("y1", yD); $("l-drain").setAttribute("y2", yD);
    $("dim-line").setAttribute("y1", yD); $("dim-line").setAttribute("y2", yT);
    $("dim-txt").setAttribute("y", ((yD + yT) / 2 + 5).toFixed(1));
    $("dim-txt").textContent = Math.abs(e).toFixed(1) + " cm";
    $("dim").style.opacity = Math.abs(e) < 0.3 ? 0 : 1;
    $("tube").setAttribute("d", "M120 " + (164 - head * K).toFixed(1) + " C 200 " + (90 - head * K).toFixed(1) +
      ", 300 " + (300 - drain * K).toFixed(1) + ", 366 " + (218 - drain * K).toFixed(1));
    $("r-dp").textContent = fmt(PA_PER_CM * e, 2) + " Pa";
    $("r-err").textContent = fmt(e, 1) + " cm";
    var names = { watch: "Watching", confirm: "Waiting 5 s to confirm", move: "Moving, try " + it + " of 4", settle: "Measuring again" };
    var txt = names[state];
    if (state === "watch" && Math.abs(e) <= TRIGGER) txt = Math.abs(e) <= TARGET ? "Holding level" : "Within tolerance";
    $("r-state").textContent = txt;
  }

  // Centimetre scale on the pole, zero at the starting level (like the drain's pressure scale)
  (function drawScale() {
    var g = $("scale"), ns = "http://www.w3.org/2000/svg";
    for (var cm = -12; cm <= 28; cm++) {
      var y = 198 - cm * K, major = cm % 5 === 0;
      var l = document.createElementNS(ns, "line");
      l.setAttribute("x1", 410); l.setAttribute("x2", major ? 420 : 415);
      l.setAttribute("y1", y); l.setAttribute("y2", y);
      l.setAttribute("stroke-width", major ? 1.2 : 0.7);
      g.appendChild(l);
      if (major) {
        var tx = document.createElementNS(ns, "text");
        tx.setAttribute("x", 446); tx.setAttribute("y", y + 3);
        tx.setAttribute("stroke", "none");
        tx.textContent = cm > 0 ? "+" + cm : String(cm);
        g.appendChild(tx);
      }
    }
  })();

  slider.addEventListener("input", function () { head = parseFloat(slider.value); });
  $("simReset").addEventListener("click", function () {
    head = 0; drain = 0; state = "watch"; slider.value = 0;
  });
  requestAnimationFrame(step);
})();

(function () {
  "use strict";
  // ------------------------------------------------------------------
  // Lightbox for schematics and poster
  // ------------------------------------------------------------------
  var lb = document.getElementById("lightbox");
  if (!lb || typeof lb.showModal !== "function") return;
  var img = lb.querySelector("img");
  document.querySelectorAll("[data-full]").forEach(function (el) {
    el.addEventListener("click", function () {
      var inner = el.querySelector("img");
      img.src = el.dataset.full;
      img.alt = inner ? inner.alt : "";
      lb.showModal();
    });
  });
  lb.addEventListener("click", function (e) { if (e.target === lb || e.target.classList.contains("lb-close")) lb.close(); });
})();

(function () {
  "use strict";
  // ------------------------------------------------------------------
  // Scroll reveals: one short fade-and-rise per block, once, and only
  // when the reader hasn't asked for reduced motion.
  // ------------------------------------------------------------------
  if (!("IntersectionObserver" in window)) return;
  if (matchMedia("(prefers-reduced-motion: reduce)").matches) return;
  var els = document.querySelectorAll(".reveal");
  document.documentElement.classList.add("js-reveal");
  var io = new IntersectionObserver(function (entries) {
    entries.forEach(function (e) {
      if (e.isIntersecting) { e.target.classList.add("in"); io.unobserve(e.target); }
    });
  }, { rootMargin: "0px 0px -8% 0px", threshold: 0.08 });
  els.forEach(function (el) { io.observe(el); });
})();
