/* 文字の置き換え（今は日本語だけ）
   JS で作る文字は tl('日本語 {0}', 値) で書いておく（{0} {1} … に値を入れる）。
   あとで英語・中国語の切替を足すときは、ここを辞書つきの版（sim-i18n の方式）に差し替える。 */
(function (global) {
  function tl(key, ...args) {
    let s = String(key);
    if (args.length) s = s.replace(/\{(\d+)\}/g, (m, i) => (args[i] === undefined ? m : args[i]));
    return s;
  }
  global.tl = tl;
})(window);
