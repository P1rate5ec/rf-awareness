// Entry point. A classic script so the same file works served from disk by `sim serve`
// and inlined into the single-file export (see README.md, "Single-file export").
//
// Served mode:   imports ./js/main.js as a normal ES module.
// Embedded mode: window.__SIM_EMBED__.files maps each path under web/ to its text. This
//                loader injects the CSS and turns every module into a blob: URL, rewriting
//                relative import specifiers so modules still find each other.
(function () {
  'use strict';
  /** @type {{files?: Record<string,string>}|undefined} */
  var embed = window.__SIM_EMBED__;
  var files = embed && embed.files;
  var urls = Object.create(null);

  function resolve(base, spec) {
    var parts = base.split('/'); parts.pop();
    spec.split('/').forEach(function (s) {
      if (s === '..') parts.pop(); else if (s !== '.') parts.push(s);
    });
    return parts.join('/');
  }

  /** Blob URL for one embedded file; JS modules get their relative imports rewritten. */
  function urlFor(path) {
    if (urls[path]) return urls[path];
    var src = files[path];
    if (typeof src !== 'string') throw new Error('Embedded file missing: ' + path);
    var isJs = /\.m?js$/.test(path);
    if (isJs && path.indexOf('vendor/') !== 0) {
      src = src.replace(/(\bfrom\s*|\bimport\s*)(["'])(\.{1,2}\/[^"']+)\2/g, function (_m, kw, q, spec) {
        return kw + q + urlFor(resolve(path, spec)) + q;
      });
    }
    var type = isJs ? 'text/javascript' : /\.css$/.test(path) ? 'text/css' : 'application/json';
    urls[path] = URL.createObjectURL(new Blob([src], { type: type }));
    return urls[path];
  }

  /** Used by the modules to locate assets (worker script, land GeoJSON) in both modes. */
  window.__SIM_ASSET__ = {
    embedded: !!files,
    url: function (path) { return files ? urlFor(path) : new URL(path, document.baseURI).href; },
    text: function (path) {
      if (files) return Promise.resolve(files[path]);
      return fetch(path).then(function (r) { if (!r.ok) throw new Error(path + ': HTTP ' + r.status); return r.text(); });
    }
  };

  function start() {
    if (files) {
      ['vendor/maplibre-gl.css', 'styles.css'].forEach(function (p) {
        if (typeof files[p] !== 'string') return;
        var s = document.createElement('style');
        s.textContent = files[p];
        document.head.appendChild(s);
      });
    }
    var entry = files ? urlFor('js/main.js') : './js/main.js';
    import(entry).catch(function (err) {
      console.error(err);
      var n = document.getElementById('notice');
      if (n) { n.hidden = false; n.className = 'notice notice-error'; n.textContent = 'The dashboard failed to start: ' + (err && err.message || err); }
    });
  }
  if (document.readyState === 'loading') document.addEventListener('DOMContentLoaded', start); else start();
})();
