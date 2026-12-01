/* Orca Robotics — workshop booking (weekend picker + Razorpay checkout) */
(function () {
  var API = (window.ORCA_BOOKING_API || '').replace(/\/$/, '');
  var DEMO = !API || API.indexOf('YOUR-PROJECT') > -1;
  var root = document.getElementById('booking');
  if (!root) return;
  var INITIAL_WEEKENDS = 3;
  var STATES = ["Andaman and Nicobar Islands","Andhra Pradesh","Arunachal Pradesh","Assam","Bihar","Chandigarh","Chhattisgarh","Dadra and Nagar Haveli and Daman and Diu","Delhi","Goa","Gujarat","Haryana","Himachal Pradesh","Jammu and Kashmir","Jharkhand","Karnataka","Kerala","Ladakh","Lakshadweep","Madhya Pradesh","Maharashtra","Manipur","Meghalaya","Mizoram","Nagaland","Odisha","Puducherry","Punjab","Rajasthan","Sikkim","Tamil Nadu","Telangana","Tripura","Uttar Pradesh","Uttarakhand","West Bengal"];
  var st = { sessions: [], sel: null, showAll: false, busy: false };

  function fmt(d, o) { return new Date(d + 'T00:00:00+05:30').toLocaleDateString('en-IN', Object.assign({ timeZone: 'Asia/Kolkata' }, o)); }
  function shortLabel(d) { return fmt(d, { weekday: 'short', day: 'numeric', month: 'short' }); }
  function longLabel(d) { return fmt(d, { weekday: 'long', day: 'numeric', month: 'long', year: 'numeric' }); }
  function esc(s) { return String(s).replace(/[&<>"']/g, function (c) { return { '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;', "'": '&#39;' }[c]; }); }
  function post(path, body, opts) {
    return fetch(API + path, Object.assign({ method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(body) }, opts || {}))
      .then(function (r) { return r.json().catch(function () { return {}; }).then(function (j) { j._status = r.status; return j; }); });
  }

  // Same rules as the server: a weekend closes Friday 1:00 PM IST one week before (8 days before Saturday). Show 6 weekends.
  function demoSessions() {
    var IST = 330 * 60000, DAY = 864e5, now = Date.now();
    var n = new Date(now + IST);
    var base = Date.UTC(n.getUTCFullYear(), n.getUTCMonth(), n.getUTCDate());
    var sat = base + ((6 - n.getUTCDay() + 7) % 7) * DAY;
    while (now + IST >= sat - 8 * DAY + 13 * 36e5) sat += 7 * DAY;
    var out = [], seats = [3, 8, 0, 10, 6, 10, 10, 9, 10, 10, 10, 10];
    for (var i = 0; i < 12; i++) {
      var d = new Date(sat + Math.floor(i / 2) * 7 * DAY + (i % 2) * DAY).toISOString().slice(0, 10);
      out.push({ date: d, seatsLeft: seats[i], status: seats[i] ? 'open' : 'full' });
    }
    return out;
  }

  function shell() {
    root.innerHTML =
      '<div class="bk__weeks" role="group" aria-label="Available sessions"></div>' +
      '<button type="button" class="bk__more" hidden>Show more dates</button>' +
      '<form class="bk__form" novalidate>' +
      '<label class="bk__field">Full name<input name="name" autocomplete="name" required maxlength="80"></label>' +
      '<div class="bk__row">' +
      '<label class="bk__field">Email<input name="email" type="email" autocomplete="email" required></label>' +
      '<label class="bk__field">Phone<input name="phone" type="tel" inputmode="numeric" autocomplete="tel" placeholder="10-digit mobile" required></label>' +
      '</div>' +
      '<label class="bk__field">Age group<select name="ageGroup" required><option value="">Select</option><option>16–17</option><option>18 and above</option></select></label>' +
      '<p class="bk__note pdp__note">Participants must be 16 years or older.</p>' +
      '<p class="bk__sub">Kit shipping address (India only)</p>' +
      '<label class="bk__field">Address line 1<input name="line1" autocomplete="address-line1" placeholder="House no., building, street" required maxlength="120"></label>' +
      '<label class="bk__field">Address line 2 (optional)<input name="line2" autocomplete="address-line2" placeholder="Area, landmark" maxlength="120"></label>' +
      '<div class="bk__row">' +
      '<label class="bk__field">City<input name="city" autocomplete="address-level2" required maxlength="60"></label>' +
      '<label class="bk__field">PIN code<input name="pin" inputmode="numeric" autocomplete="postal-code" maxlength="6" required></label>' +
      '</div>' +
      '<label class="bk__field">State<select name="state" autocomplete="address-level1" required><option value="">Select</option>' + STATES.map(function (s) { return '<option>' + s + '</option>'; }).join('') + '</select></label>' +
      '<p class="bk__err" aria-live="polite"></p>' +
      '<button type="submit" class="pdp__book bk__pay" disabled>Select a session</button>' +
      '<p class="pdp__note">Booking for each weekend closes at 1:00 PM IST on the Friday one week before the weekend. Kits are dispatched after booking, so if you book close to your session your kit may arrive after it. Fees are not refundable.</p>' +
      '</form>';
    root.querySelector('.bk__more').addEventListener('click', function () { st.showAll = true; renderSlots(); });
    root.querySelector('.bk__form').addEventListener('submit', submit);
  }

  function renderSlots() {
    var wrap = root.querySelector('.bk__weeks'), html = '';
    var weeks = [];
    for (var i = 0; i < st.sessions.length; i += 2) weeks.push(st.sessions.slice(i, i + 2));
    var shown = st.showAll ? weeks : weeks.slice(0, INITIAL_WEEKENDS);
    shown.forEach(function (w) {
      html += '<div class="bk__week">' + w.map(function (s) {
        var open = s.status === 'open' && s.seatsLeft > 0;
        var note = s.status === 'blocked' ? 'Unavailable' : !open ? 'Sold out' : s.seatsLeft <= 3 ? 'Only ' + s.seatsLeft + ' left' : s.seatsLeft + ' seats left';
        return '<button type="button" class="bk__slot' + (open && s.seatsLeft <= 3 ? ' is-low' : '') + '" data-date="' + s.date + '" aria-pressed="' + (st.sel === s.date) + '"' + (open ? '' : ' disabled') + '><b>' + shortLabel(s.date) + '</b><span>' + note + '</span></button>';
      }).join('') + '</div>';
    });
    wrap.innerHTML = html;
    wrap.querySelectorAll('.bk__slot').forEach(function (b) {
      b.addEventListener('click', function () { st.sel = b.dataset.date; renderSlots(); err(''); });
    });
    root.querySelector('.bk__more').hidden = st.showAll || weeks.length <= INITIAL_WEEKENDS;
    var pay = root.querySelector('.bk__pay');
    if (!st.busy) {
      pay.disabled = !st.sel;
      pay.innerHTML = st.sel ? 'Pay ₹299 · ' + esc(shortLabel(st.sel)) + ' <span class="arrow"></span>' : 'Select a session';
    }
  }

  function err(msg) { var e = root.querySelector('.bk__err'); if (e) e.textContent = msg; }
  function busy(on, label) {
    st.busy = on;
    var pay = root.querySelector('.bk__pay');
    if (on) { pay.disabled = true; pay.textContent = label || 'Please wait…'; } else renderSlots();
  }

  function load() {
    var p = DEMO ? Promise.resolve({ sessions: demoSessions() })
      : fetch(API + '/sessions').then(function (r) { if (!r.ok) throw new Error(); return r.json(); });
    return p.then(function (d) {
      st.sessions = d.sessions || [];
      if (!root.querySelector('.bk__form')) shell();
      var cur = st.sessions.filter(function (s) { return s.date === st.sel; })[0];
      if (cur && !(cur.status === 'open' && cur.seatsLeft > 0)) st.sel = null;
      renderSlots();
    }).catch(function () {
      root.innerHTML = '<p class="bk__err">Could not load sessions. Please refresh the page, or WhatsApp us on 8147013284.</p>';
    });
  }

  function readForm(f) {
    var phone = f.phone.value.replace(/\D/g, '');
    if (phone.length === 12 && phone.indexOf('91') === 0) phone = phone.slice(2);
    var v = { date: st.sel, name: f.name.value.trim(), email: f.email.value.trim(), phone: phone, ageGroup: f.ageGroup.value,
      address: { line1: f.line1.value.trim(), line2: f.line2.value.trim(), city: f.city.value.trim(), state: f.state.value, pin: f.pin.value.replace(/\D/g, '') } };
    if (!v.date) return [null, 'Please select a session.'];
    if (v.name.length < 2) return [null, 'Please enter your full name.'];
    if (!/^[^\s@]+@[^\s@]+\.[^\s@]{2,}$/.test(v.email)) return [null, 'Please enter a valid email address.'];
    if (!/^[6-9]\d{9}$/.test(v.phone)) return [null, 'Please enter a valid 10-digit Indian mobile number.'];
    if (!v.ageGroup) return [null, 'Please select your age group. Participants must be 16 or older.'];
    if (v.address.line1.length < 5) return [null, 'Please enter your street address.'];
    if (v.address.city.length < 2) return [null, 'Please enter your city.'];
    if (!/^[1-9]\d{5}$/.test(v.address.pin)) return [null, 'Please enter a valid 6-digit PIN code.'];
    if (!v.address.state) return [null, 'Please select your state.'];
    return [v, null];
  }

  function success(v, bookingId, demo) {
    root.innerHTML = '<div class="bk__ok">' + (demo ? '<span class="bk__demo">Preview mode · no payment taken</span>' : '') +
      '<h3>You are booked</h3>' +
      '<p><strong>' + esc(longLabel(v.date)) + '</strong><br>11:00 AM – 1:30 PM IST · Live online</p>' +
      '<p>We have emailed the joining link and details to <strong>' + esc(v.email) + '</strong>. Your kit will be shipped to:</p>' +
      '<p>' + esc([v.address.line1, v.address.line2, v.address.city + ', ' + v.address.state + ' ' + v.address.pin].filter(Boolean).join(', ')) + '</p>' +
      (bookingId ? '<p>Booking ID: <strong>' + esc(bookingId) + '</strong></p>' : '') +
      '<p>Questions? WhatsApp <a href="https://wa.me/918147013284">8147013284</a> or email <a href="mailto:support@orcarobotics.in">support@orcarobotics.in</a>.</p></div>';
  }

  function submit(e) {
    e.preventDefault();
    if (st.busy) return;
    var r = readForm(e.target), v = r[0];
    if (!v) return err(r[1]);
    err('');
    if (DEMO) { busy(true, 'Processing…'); return setTimeout(function () { success(v, 'DEMO-' + Date.now().toString(36).toUpperCase(), true); }, 700); }
    if (!window.Razorpay) return err('Payment could not load. Please check your connection and refresh.');
    busy(true, 'Reserving your seat…');
    post('/order', v).then(function (o) {
      if (o._status !== 200) {
        busy(false);
        if (o.error === 'full' || o.error === 'unavailable' || o.error === 'closed') { err('That session is no longer available. Please pick another.'); st.sel = null; return load(); }
        return err(o.message || 'Something went wrong. Please try again.');
      }
      var done = false;
      var rzp = new window.Razorpay({
        key: o.keyId, order_id: o.orderId, amount: o.amount, currency: 'INR',
        name: 'Orca Robotics', description: 'Electronics workshop · ' + shortLabel(v.date),
        prefill: { name: v.name, email: v.email, contact: '+91' + v.phone },
        notes: { bookingId: o.bookingId },
        theme: { color: '#E87722' },
        timeout: 840,
        handler: function (resp) {
          done = true;
          busy(true, 'Confirming payment…');
          post('/verify', { bookingId: o.bookingId, razorpay_order_id: resp.razorpay_order_id, razorpay_payment_id: resp.razorpay_payment_id, razorpay_signature: resp.razorpay_signature })
            .then(function (x) {
              if (x._status === 200) return success(v, o.bookingId);
              busy(false);
              err('Payment received, but we could not confirm it here. You will get a confirmation email shortly. If not, contact us with payment ID ' + resp.razorpay_payment_id + '.');
            })
            .catch(function () { busy(false); err('Payment received. You will get a confirmation email shortly. Payment ID: ' + resp.razorpay_payment_id + '.'); });
        },
        modal: {
          ondismiss: function () {
            if (done) return;
            post('/cancel', { bookingId: o.bookingId, orderId: o.orderId }, { keepalive: true }).catch(function () {});
            busy(false); err('Payment cancelled. Your seat was not booked.'); load();
          }
        }
      });
      rzp.on('payment.failed', function (f) { err('Payment failed: ' + ((f.error && f.error.description) || 'please try again') + '.'); });
      rzp.open();
    }).catch(function () { busy(false); err('Could not reach the booking server. Please try again.'); });
  }

  load();
  setInterval(function () { if (!st.busy && !document.hidden && root.querySelector('.bk__form')) load(); }, 60000);
})();
