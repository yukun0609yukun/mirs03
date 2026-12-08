/* live_stock.js - 気分の画面 (mood.html) のメニューカードに、本体(1台目)のいまの残数を「残り12食」の形で足す。
 *
 * talk_server が TALK_MENU_SOURCE_URL を設定されているときだけ、mood.html の末尾に読み込まれる (mood.html のファイル自体は変えない)。
 * 残数は GET /api/live_menu から読む。取得に失敗した・古いとき、対応するメニューが無いときは match が空になり、何も出さない
 * (嘘の残数を出さない)。ページの動き (選ぶ・おすすめ) は変えない。表示を足すだけ。docs/ipad_talk_menu_sync.md
 */
(function () {
  var SLOTS = ['A', 'B', 'C'];
  var stock = {};
  var last = '';

  var st = document.createElement('style');
  st.textContent = '.meal-stock{margin-top:6px;display:inline-block;padding:3px 9px;border-radius:10px;font-size:13px;font-weight:700;background:#e8f3ee;color:#2d6757}'
    + '.meal-stock.low{background:#fdf0eb;color:#b25b43}.meal-stock.soldout{background:#eee;color:#777}'
    + '@media(max-width:640px){.meal-stock{font-size:11px;padding:2px 7px}}';
  document.head.appendChild(st);

  function badges() {
    try {
      document.querySelectorAll('#mealGrid .meal-card').forEach(function (card) {
        var old = card.querySelector('.meal-stock');
        if (old) old.remove();
        var i = meals.findIndex(function (m) { return m.id === card.dataset.meal; });
        var s = stock[SLOTS[i]];
        var info = card.querySelector('.meal-info');
        if (!s || !s.label || !info) return;
        var d = document.createElement('div');
        d.className = 'meal-stock ' + (s.state || '');
        d.textContent = s.label + (s.state === 'low' ? '(残りわずか)' : '');
        var t = info.querySelector('.meal-title');
        if (t && t.nextSibling) info.insertBefore(d, t.nextSibling); else info.appendChild(d);
      });
    } catch (e) { /* 表示を足すだけ。失敗しても画面は変えない */ }
  }

  var orig = window.renderMeals;
  if (typeof orig === 'function') {
    window.renderMeals = function () {
      var r = orig.apply(this, arguments);
      badges();
      return r;
    };
  }

  function refresh() {
    var date = (typeof menuDate !== 'undefined' && menuDate) || new URLSearchParams(location.search).get('date');
    fetch('/api/live_menu' + (date ? '?date=' + encodeURIComponent(date) : ''), { cache: 'no-store' })
      .then(function (r) { return r.json(); })
      .then(function (d) { stock = (d && d.ok && d.match) || {}; })
      .catch(function () { stock = {}; })
      .then(function () {
        var key = JSON.stringify(stock);
        if (key !== last) { last = key; badges(); }
      });
  }

  refresh();
  setInterval(refresh, 30000);
})();
