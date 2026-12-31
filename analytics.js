/* Google Tag Manager and the cookie banner, for every page of the site.
   The container holds the Google Analytics tag, so don't add that tag to the
   pages as well: every visit would be counted twice. */
(function () {
  var CONTAINER_ID = "GTM-KTZWF94V";
  var MEASUREMENT_ID = "G-8C7CBPMP99"; // the Analytics tag inside the container

  // Visits are counted on the live site only, not in previews or local copies.
  var host = location.hostname;
  var isLive = host === "orcarobotics.in" || host === "www.orcarobotics.in";
  var KEY = "orca-analytics-consent"; // "yes" or "no"
  var loaded = false;
  var banner = null;

  function saved() {
    try { return localStorage.getItem(KEY); } catch (e) { return null; }
  }
  function save(value) {
    try { localStorage.setItem(KEY, value); } catch (e) {}
  }

  // Tag Manager loads only from here, and only after a yes.
  function start() {
    window["ga-disable-" + MEASUREMENT_ID] = false;
    if (!isLive || loaded) return;
    loaded = true;
    window.dataLayer = window.dataLayer || [];
    window.gtag = function () { window.dataLayer.push(arguments); };
    window.gtag("js", new Date());
    window.dataLayer.push({ "gtm.start": Date.now(), event: "gtm.js" });
    var s = document.createElement("script");
    s.async = true;
    s.src = "https://www.googletagmanager.com/gtm.js?id=" + CONTAINER_ID;
    document.head.appendChild(s);
  }

  // A no, or a change of mind: stop sending and remove the analytics cookies.
  function stop() {
    window["ga-disable-" + MEASUREMENT_ID] = true;
    document.cookie.split(";").forEach(function (c) {
      var name = c.split("=")[0].trim();
      if (name !== "_ga" && name.indexOf("_ga_") !== 0) return;
      ["", "; domain=" + host, "; domain=.orcarobotics.in"].forEach(function (d) {
        document.cookie = name + "=; expires=Thu, 01 Jan 1970 00:00:00 GMT; path=/" + d;
      });
    });
  }

  function choose(value) {
    save(value);
    if (banner) { banner.remove(); banner = null; }
    if (value === "yes") return start();
    stop();
    if (loaded) location.reload(); // unload tags that are already running
  }

  function showBanner() {
    if (banner) return;
    banner = document.createElement("section");
    banner.className = "orca-cookies";
    banner.setAttribute("aria-label", "Cookie choices");
    banner.innerHTML =
      "<p>We would like to use Google Analytics cookies to see which pages people visit. " +
      'They load only if you accept. <a href="privacy.html">Privacy Policy</a></p>' +
      '<div><button type="button" data-choice="no">Decline</button>' +
      '<button type="button" data-choice="yes">Accept</button></div>';
    banner.addEventListener("click", function (e) {
      var b = e.target.closest("[data-choice]");
      if (b) choose(b.getAttribute("data-choice"));
    });
    document.body.appendChild(banner);
  }

  var css = document.createElement("style");
  css.textContent =
    ".orca-cookies{position:fixed;left:16px;right:16px;bottom:16px;z-index:9000;max-width:460px;box-sizing:border-box;padding:18px 20px;background:#fff;color:#111;border:1px solid #111;font:15px/1.5 'DM Sans',system-ui,sans-serif}" +
    ".orca-cookies p{margin:0 0 14px;color:#111}" +
    ".orca-cookies a{color:#111;text-decoration:underline}" +
    ".orca-cookies div{display:flex;gap:10px}" +
    ".orca-cookies button{flex:1;min-height:44px;border:1px solid #111;border-radius:0;background:#111;color:#fff;font:inherit;font-weight:600;cursor:pointer}" +
    ".orca-cookies button:focus-visible,.orca-cookies-link:focus-visible{outline:3px solid #E87722;outline-offset:2px}" +
    ".orca-cookies-link{padding:0;border:0;background:none;color:inherit;font:inherit;cursor:pointer}";
  document.head.appendChild(css);

  // "Cookie settings" in the footer lets people change their answer later.
  var links = document.querySelector(".footer__links");
  if (links) {
    var li = document.createElement("li");
    li.innerHTML = '<button type="button" class="orca-cookies-link">Cookie settings</button>';
    li.firstChild.addEventListener("click", showBanner);
    links.appendChild(li);
  }

  if (saved() === "yes") start();
  else if (saved() !== "no") showBanner();
})();
