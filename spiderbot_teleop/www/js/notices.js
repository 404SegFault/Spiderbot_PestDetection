// notify(): a short message in the header (a new sign, saved, can't do that), for 8 s.
const pill = document.getElementById("notice");
let timer = 0;

export function notify(text, ok) {
  pill.textContent = text;
  pill.className = "pill " + (ok ? "ok" : "warn");
  pill.hidden = false;
  clearTimeout(timer);
  timer = setTimeout(() => { pill.hidden = true; }, 8000);
}
