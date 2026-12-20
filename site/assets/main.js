// The Self Balancing Cube: small page behaviours. No libraries.
(function () {
  // top bar border once scrolled
  var bar = document.querySelector(".topbar");
  function onScroll() { bar.classList.toggle("scrolled", window.scrollY > 8); }
  window.addEventListener("scroll", onScroll, { passive: true });
  onScroll();

  // highlight the nav link of the section in view
  var links = {};
  document.querySelectorAll(".topbar nav a").forEach(function (a) { links[a.getAttribute("href").slice(1)] = a; });
  if ("IntersectionObserver" in window) {
    var navObs = new IntersectionObserver(function (entries) {
      entries.forEach(function (e) {
        var a = links[e.target.id];
        if (a && e.isIntersecting) {
          Object.keys(links).forEach(function (k) { links[k].classList.remove("active"); });
          a.classList.add("active");
        }
      });
    }, { rootMargin: "-45% 0px -50% 0px" });
    Object.keys(links).forEach(function (id) { var s = document.getElementById(id); if (s) navObs.observe(s); });

    // fade sections in
    var rev = new IntersectionObserver(function (entries) {
      entries.forEach(function (e) { if (e.isIntersecting) { e.target.classList.add("in"); rev.unobserve(e.target); } });
    }, { rootMargin: "0px 0px -8% 0px" });
    document.querySelectorAll(".split, .terms, .renders, .results, .numbers, .steps").forEach(function (el) {
      el.classList.add("reveal"); rev.observe(el);
    });
  }

  // control law: hovering a term card lights up its part of the equation, and back
  document.querySelectorAll("[data-k]").forEach(function (el) {
    var k = el.getAttribute("data-k");
    function lit(on) { document.querySelectorAll('[data-k="' + k + '"]').forEach(function (x) { x.classList.toggle("lit", on); }); }
    el.addEventListener("mouseenter", function () { lit(true); });
    el.addEventListener("mouseleave", function () { lit(false); });
  });

  // tuning tabs
  var tabs = Array.prototype.slice.call(document.querySelectorAll('.tabs [role="tab"]'));
  function select(t) {
    tabs.forEach(function (x) {
      var on = x === t;
      x.setAttribute("aria-selected", on);
      x.tabIndex = on ? 0 : -1;
      document.getElementById(x.getAttribute("aria-controls")).hidden = !on;
    });
  }
  tabs.forEach(function (t, i) {
    t.addEventListener("click", function () { select(t); });
    t.addEventListener("keydown", function (e) {
      var d = e.key === "ArrowRight" ? 1 : e.key === "ArrowLeft" ? -1 : 0;
      if (d) { var n = tabs[(i + d + tabs.length) % tabs.length]; select(n); n.focus(); e.preventDefault(); }
    });
  });

  // lightbox for the wiring diagram
  var lb = document.querySelector(".lightbox"), lbImg = lb.querySelector("img");
  document.querySelectorAll(".zoom").forEach(function (a) {
    a.addEventListener("click", function (e) {
      e.preventDefault();
      lbImg.src = a.getAttribute("data-full");
      lbImg.alt = a.getAttribute("data-alt") || "";
      lb.hidden = false;
    });
  });
  function close() { lb.hidden = true; }
  lb.addEventListener("click", close);
  document.addEventListener("keydown", function (e) { if (e.key === "Escape" && !lb.hidden) close(); });

  // simulator: only load it (about 1 MB plus WebGL) when someone asks for it
  var start = document.getElementById("simstart");
  if (start) start.addEventListener("click", function () {
    var f = document.createElement("iframe");
    f.src = "sim/?embed";
    f.title = "3D simulator of the cube";
    f.setAttribute("allow", "fullscreen");
    start.replaceWith(f);
    f.focus();
  });
})();
