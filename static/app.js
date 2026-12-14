// Short selector helpers keep the DOM lookups below readable. The spread in
// $$ converts NodeList into an array so normal array methods such as map/forEach
// are available consistently.
const $ = (selector) => document.querySelector(selector);
const $$ = (selector) => [...document.querySelectorAll(selector)];

// Tabs use data-panel to link each button to the section whose id matches it.
// Only the selected button and panel receive the active class; CSS then hides
// inactive panels without removing their contents or entered values.
$$('.tab').forEach(button => button.addEventListener('click', () => {
  $$('.tab').forEach(item => item.classList.toggle('active', item === button));
  $$('.panel').forEach(panel => panel.classList.toggle('active', panel.id === button.dataset.panel));
}));

// Read numeric values from the form. data-key and data-position attributes in
// index.html are the contract connecting these controls to Python config keys.
function number(key) { return Number($(`[data-key="${key}"]`).value); }
function config() {
  // Axis indices 0, 1, and 2 represent X, Y, and Z, in that order, matching
  // the three-coordinate positions expected by app.py's build_drone function.
  const positions = kind => [0, 1, 2].map(axis => Number($(`[data-position="${kind}"][data-axis="${axis}"]`).value));
  return {
    arm_length: number('arm_length'), frame_mass: number('frame_mass'), motor_mass: number('motor_mass'),
    battery_mass: number('battery_mass'), fc_mass: number('fc_mass'), propeller_mass: number('propeller_mass'),
    electronics_mass: number('electronics_mass'), battery_position: positions('battery'),
    electronics_position: positions('electronics'), k_t: number('k_t'), k_q: number('k_q'),
    max_rpm: number('max_rpm'), spin_directions: $$('[data-spin]').map(input => Number(input.value))
  };
}

// Formatting helpers ensure displayed calculations have predictable precision.
function fmt(value, digits=3) { return Number(value).toFixed(digits); }
// Metrics are repeated on the Design and Analysis panels, so build their markup
// in one place to keep labels and visual structure consistent.
function metric(label, value) { return `<div class="metric"><span>${label}</span><strong>${value}</strong></div>`; }

// Draw a top-down SVG sketch from the current design and server-computed center
// of gravity. SVG coordinates increase downwards, so pt() reverses the Y axis
// to match the usual Cartesian convention used for the model positions.
function drawLayout(result) {
  const svg = $('#layout'), c = config(), size = 440, midX = 220, midY = 160;
  // Expand the drawing bounds to include the arms and movable components, then
  // apply one shared scale so distances remain proportional in both axes.
  const extent = Math.max(c.arm_length * 1.45, Math.abs(c.battery_position[0]) + .16,
    Math.abs(c.battery_position[1]) + .16, Math.abs(c.electronics_position[0]) + .08,
    Math.abs(c.electronics_position[1]) + .08, .3);
  const scale = 135 / extent;
  const pt = (x, y) => [midX + x * scale, midY - y * scale];
  // Match build_drone's four diagonal motor locations and motor numbering.
  const motors = [[1,1],[-1,1],[-1,-1],[1,-1]].map(([x,y]) => [x*c.arm_length/Math.sqrt(2), y*c.arm_length/Math.sqrt(2)]);
  const cg = result.center_of_gravity_m;
  const lines = motors.map(([x,y]) => { const [px,py]=pt(x,y); return `<line x1="${midX}" y1="${midY}" x2="${px}" y2="${py}" stroke="#8290a5" stroke-width="9" stroke-linecap="round"/>`; }).join('');
  const circles = motors.map(([x,y],i) => { const [px,py]=pt(x,y); return `<circle cx="${px}" cy="${py}" r="16" fill="#3478c8" stroke="white" stroke-width="3"/><text x="${px}" y="${py+4}" text-anchor="middle" font-size="10" fill="white">${i+1}</text>`; }).join('');
  const [bx,by]=pt(...c.battery_position); const [ex,ey]=pt(...c.electronics_position); const [cx,cy]=pt(cg[0],cg[1]);
  // The battery is always shown; zero-mass optional electronics are omitted.
  // The red cross comes from the Python mass-properties calculation, not an
  // approximation in this drawing code.
  svg.innerHTML = `<rect x="${bx-18}" y="${by-11}" width="36" height="22" rx="4" fill="#f0a23b" stroke="white" stroke-width="2"/>` +
    (c.electronics_mass > 0 ? `<rect x="${ex-7}" y="${ey-7}" width="14" height="14" transform="rotate(45 ${ex} ${ey})" fill="#16a34a" stroke="white"/>` : '') +
    lines + circles + `<rect x="${midX-4}" y="${midY-4}" width="8" height="8" fill="#46536b"/>` +
    `<path d="M ${cx-7} ${cy-7} L ${cx+7} ${cy+7} M ${cx-7} ${cy+7} L ${cx+7} ${cy-7}" stroke="#dc2626" stroke-width="3"/>`;
}

// Send the current configuration to the analysis endpoint and update every
// dependent view from its response. Keeping the server authoritative means the
// displayed mass, inertia, trim, and center of gravity use the same model as
// the simulation endpoint.
async function refresh() {
  const error = $('#design-error'); error.textContent = '';
  try {
    // POST JSON because the browser form object must be converted into the
    // Python configuration dictionary expected by /api/analyze.
    const response = await fetch('/api/analyze', {method:'POST', headers:{'Content-Type':'application/json'}, body:JSON.stringify(config())});
    const data = await response.json(); if (!response.ok) throw new Error(data.error || 'Analysis failed');
    // The API returns SI mass properties plus mass_g for the UI's gram-based
    // inputs. Populate the summary twice because each panel has its own region.
    $('#design-metrics').innerHTML = metric('Total mass', `${fmt(data.mass_g,1)} g`) + metric('Hover RPM', fmt(data.hover_rpm,0)) + metric('Thrust to weight', `${fmt(data.thrust_to_weight,2)} : 1`);
    $('#analysis-metrics').innerHTML = metric('Total mass', `${fmt(data.mass_g,1)} g`) + metric('Hover RPM', fmt(data.hover_rpm,0)) + metric('Thrust to weight', `${fmt(data.thrust_to_weight,2)} : 1`);
    $('#cg').textContent = JSON.stringify(data.center_of_gravity_m.map(v=>Number(v.toFixed(5))), null, 2);
    $('#inertia').textContent = data.inertia_kg_m2.map(row => '[ ' + row.map(v=>fmt(v,6)).join(', ') + ' ]').join('\n');
    $('#trim').textContent = data.trim_rpms.map(v=>fmt(v,1)).join(' RPM\n') + ' RPM';
    drawLayout(data);
  } catch (errorValue) {
    // Keep failures near the design controls so invalid values or a stopped
    // server are visible without replacing the rest of the page.
    error.textContent = errorValue.message;
  }
}

let refreshTimer;
// Debounce edits: wait until typing pauses briefly before requesting a complete
// recalculation, reducing redundant requests while keeping the preview live.
$$('input').forEach(input => input.addEventListener('input', () => {
  clearTimeout(refreshTimer); refreshTimer = setTimeout(refresh, 180);
}));

// Convert the returned time and altitude arrays into chart coordinates. The
// endpoints are derived from the data so the curve fills the available plot
// area even when the user changes duration or the drone lands early.
function drawTrajectory(times, altitudes) {
  const svg=$('#trajectory'), W=800, H=360, pad=48;
  const t0=times[0], t1=times[times.length-1], lo=Math.min(...altitudes), hi=Math.max(...altitudes);
  const ylo=Math.min(0,lo), yhi=Math.max(ylo+1,hi), tx=t=>pad+(t-t0)/(t1-t0||1)*(W-2*pad), ty=y=>H-pad-(y-ylo)/(yhi-ylo)*(H-2*pad);
  // SVG polyline accepts a space-separated list of x,y pairs. Matching each
  // altitude to its time index preserves the solver's sample sequence.
  const points=times.map((t,i)=>`${tx(t).toFixed(1)},${ty(altitudes[i]).toFixed(1)}`).join(' ');
  svg.innerHTML=`<line x1="${pad}" y1="${pad}" x2="${pad}" y2="${H-pad}" stroke="#65748b"/><line x1="${pad}" y1="${H-pad}" x2="${W-pad}" y2="${H-pad}" stroke="#65748b"/><polyline points="${points}" fill="none" stroke="#2868b2" stroke-width="3"/><text x="${W/2}" y="${H-8}" text-anchor="middle" fill="#46546b">Time (s)</text><text x="15" y="${H/2}" transform="rotate(-90 15 ${H/2})" text-anchor="middle" fill="#46546b">Altitude (m)</text><text x="${pad}" y="${pad-10}" fill="#64748b">${fmt(yhi,1)} m</text><text x="${pad}" y="${H-pad+19}" fill="#64748b">${fmt(ylo,1)} m</text><text x="${pad}" y="${H-22}" fill="#64748b">${fmt(t0,1)} s</text><text x="${W-pad}" y="${H-22}" text-anchor="end" fill="#64748b">${fmt(t1,1)} s</text>`;
}

// Submit configuration and one RPM command per motor to the simulation API.
// The button is disabled during the request to prevent duplicate long-running
// simulations; finally restores it even when the request fails.
$('#simulate').addEventListener('click', async event => {
  const button=event.currentTarget, error=$('#simulation-error'); error.textContent='';
  button.disabled=true; button.textContent='Simulating…';
  try {
    // Request field names mirror run_simulation() in app.py. RPM controls are
    // read in document order, which corresponds to motors 1 through 4.
    const payload={config:config(), initial_altitude:Number($('#initial-altitude').value), duration:Number($('#duration').value), dt:Number($('#dt').value), motor_rpms:$$('[data-rpm]').map(input=>Number(input.value))};
    const response=await fetch('/api/simulate',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(payload)});
    const data=await response.json(); if(!response.ok) throw new Error(data.error || 'Simulation failed');
    // The server supplies aligned arrays and a landed flag; use both for the
    // plot and for a plain-language completion status.
    drawTrajectory(data.time_s,data.altitude_m);
    $('#simulation-result').textContent=data.landed ? `Ground contact detected at ${fmt(data.time_s.at(-1),2)} s.` : `Simulation completed through ${fmt(data.time_s.at(-1),2)} s.`;
  } catch (errorValue) {
    // Display validation/API errors next to the simulation controls.
    error.textContent=errorValue.message;
  }
  finally { button.disabled=false; button.textContent='Run simulation'; }
});

// Populate the summaries and layout from the HTML defaults as soon as the
// deferred script runs after the document has been parsed.
refresh();
