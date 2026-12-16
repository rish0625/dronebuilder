// These helpers keep element lookups short. $$ returns an array of matches.
const $ = (selector) => document.querySelector(selector);
const $$ = (selector) => [...document.querySelectorAll(selector)];

// Each tab opens the panel named by its data-panel value.
$$('.tab').forEach(button => button.addEventListener('click', () => {
  $$('.tab').forEach(item => item.classList.toggle('active', item === button));
  $$('.panel').forEach(panel => panel.classList.toggle('active', panel.id === button.dataset.panel));
}));

// Read form values using the keys expected by the Python API.
function number(key) { return Number($(`[data-key="${key}"]`).value); }
function config() {
  // Read each position in X, Y, Z order.
  const positions = kind => [0, 1, 2].map(axis => Number($(`[data-position="${kind}"][data-axis="${axis}"]`).value));
  return {
    arm_length: number('arm_length'), frame_mass: number('frame_mass'), motor_mass: number('motor_mass'),
    battery_mass: number('battery_mass'), fc_mass: number('fc_mass'), propeller_mass: number('propeller_mass'),
    electronics_mass: number('electronics_mass'), battery_position: positions('battery'),
    electronics_position: positions('electronics'), k_t: number('k_t'), k_q: number('k_q'),
    max_rpm: number('max_rpm'), spin_directions: $$('[data-spin]').map(input => Number(input.value))
  };
}

// Format values to a consistent number of decimal places.
function fmt(value, digits=3) { return Number(value).toFixed(digits); }
// Reuse the same metric layout on both panels.
function metric(label, value) { return `<div class="metric"><span>${label}</span><strong>${value}</strong></div>`; }

// Draw the design from above, including the center of gravity from the server.
// Flip Y because SVG coordinates increase downward.
function drawLayout(result) {
  const svg = $('#layout'), c = config(), size = 440, midX = 220, midY = 160;
  // Fit the arms and movable parts while keeping the same scale on both axes.
  const extent = Math.max(c.arm_length * 1.45, Math.abs(c.battery_position[0]) + .16,
    Math.abs(c.battery_position[1]) + .16, Math.abs(c.electronics_position[0]) + .08,
    Math.abs(c.electronics_position[1]) + .08, .3);
  const scale = 135 / extent;
  const pt = (x, y) => [midX + x * scale, midY - y * scale];
  // Use the same motor positions and numbering as the Python model.
  const motors = [[1,1],[-1,1],[-1,-1],[1,-1]].map(([x,y]) => [x*c.arm_length/Math.sqrt(2), y*c.arm_length/Math.sqrt(2)]);
  const cg = result.center_of_gravity_m;
  const lines = motors.map(([x,y]) => { const [px,py]=pt(x,y); return `<line x1="${midX}" y1="${midY}" x2="${px}" y2="${py}" stroke="#8290a5" stroke-width="9" stroke-linecap="round"/>`; }).join('');
  const circles = motors.map(([x,y],i) => { const [px,py]=pt(x,y); return `<circle cx="${px}" cy="${py}" r="16" fill="#3478c8" stroke="white" stroke-width="3"/><text x="${px}" y="${py+4}" text-anchor="middle" font-size="10" fill="white">${i+1}</text>`; }).join('');
  const [bx,by]=pt(...c.battery_position); const [ex,ey]=pt(...c.electronics_position); const [cx,cy]=pt(cg[0],cg[1]);
  // Hide optional electronics when their mass is zero. The server calculates
  // the center of gravity shown by the red cross.
  svg.innerHTML = `<rect x="${bx-18}" y="${by-11}" width="36" height="22" rx="4" fill="#f0a23b" stroke="white" stroke-width="2"/>` +
    (c.electronics_mass > 0 ? `<rect x="${ex-7}" y="${ey-7}" width="14" height="14" transform="rotate(45 ${ex} ${ey})" fill="#16a34a" stroke="white"/>` : '') +
    lines + circles + `<rect x="${midX-4}" y="${midY-4}" width="8" height="8" fill="#46536b"/>` +
    `<path d="M ${cx-7} ${cy-7} L ${cx+7} ${cy+7} M ${cx-7} ${cy+7} L ${cx+7} ${cy-7}" stroke="#dc2626" stroke-width="3"/>`;
}

// Send the design to the server and update the summary and drawing.
async function refresh() {
  const error = $('#design-error'); error.textContent = '';
  try {
    // Send the form values as JSON to the analysis API.
    const response = await fetch('/api/analyze', {method:'POST', headers:{'Content-Type':'application/json'}, body:JSON.stringify(config())});
    const data = await response.json(); if (!response.ok) throw new Error(data.error || 'Analysis failed');
    // Show the returned results on both panels. Mass is displayed in grams.
    $('#design-metrics').innerHTML = metric('Total mass', `${fmt(data.mass_g,1)} g`) + metric('Hover RPM', fmt(data.hover_rpm,0)) + metric('Thrust to weight', `${fmt(data.thrust_to_weight,2)} : 1`);
    $('#analysis-metrics').innerHTML = metric('Total mass', `${fmt(data.mass_g,1)} g`) + metric('Hover RPM', fmt(data.hover_rpm,0)) + metric('Thrust to weight', `${fmt(data.thrust_to_weight,2)} : 1`);
    $('#cg').textContent = JSON.stringify(data.center_of_gravity_m.map(v=>Number(v.toFixed(5))), null, 2);
    $('#inertia').textContent = data.inertia_kg_m2.map(row => '[ ' + row.map(v=>fmt(v,6)).join(', ') + ' ]').join('\n');
    $('#trim').textContent = data.trim_rpms.map(v=>fmt(v,1)).join(' RPM\n') + ' RPM';
    drawLayout(data);
  } catch (errorValue) {
    // Show errors beside the design controls.
    error.textContent = errorValue.message;
  }
}

let refreshTimer;
// Recalculate shortly after the user stops typing.
$$('input').forEach(input => input.addEventListener('input', () => {
  clearTimeout(refreshTimer); refreshTimer = setTimeout(refresh, 180);
}));

// Scale the chart to fit the returned time and altitude values.
function drawTrajectory(times, altitudes) {
  const svg=$('#trajectory'), W=800, H=360, pad=48;
  const t0=times[0], t1=times[times.length-1], lo=Math.min(...altitudes), hi=Math.max(...altitudes);
  const ylo=Math.min(0,lo), yhi=Math.max(ylo+1,hi), tx=t=>pad+(t-t0)/(t1-t0||1)*(W-2*pad), ty=y=>H-pad-(y-ylo)/(yhi-ylo)*(H-2*pad);
  // Pair each altitude with its matching time for the SVG line.
  const points=times.map((t,i)=>`${tx(t).toFixed(1)},${ty(altitudes[i]).toFixed(1)}`).join(' ');
  svg.innerHTML=`<line x1="${pad}" y1="${pad}" x2="${pad}" y2="${H-pad}" stroke="#65748b"/><line x1="${pad}" y1="${H-pad}" x2="${W-pad}" y2="${H-pad}" stroke="#65748b"/><polyline points="${points}" fill="none" stroke="#2868b2" stroke-width="3"/><text x="${W/2}" y="${H-8}" text-anchor="middle" fill="#46546b">Time (s)</text><text x="15" y="${H/2}" transform="rotate(-90 15 ${H/2})" text-anchor="middle" fill="#46546b">Altitude (m)</text><text x="${pad}" y="${pad-10}" fill="#64748b">${fmt(yhi,1)} m</text><text x="${pad}" y="${H-pad+19}" fill="#64748b">${fmt(ylo,1)} m</text><text x="${pad}" y="${H-22}" fill="#64748b">${fmt(t0,1)} s</text><text x="${W-pad}" y="${H-22}" text-anchor="end" fill="#64748b">${fmt(t1,1)} s</text>`;
}

// Send the design and motor speeds to the simulation API.
$('#simulate').addEventListener('click', async event => {
  const button=event.currentTarget, error=$('#simulation-error'); error.textContent='';
  button.disabled=true; button.textContent='Simulating…';
  try {
    // Send one RPM value for each motor, in motor order.
    const payload={config:config(), initial_altitude:Number($('#initial-altitude').value), duration:Number($('#duration').value), dt:Number($('#dt').value), motor_rpms:$$('[data-rpm]').map(input=>Number(input.value))};
    const response=await fetch('/api/simulate',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(payload)});
    const data=await response.json(); if(!response.ok) throw new Error(data.error || 'Simulation failed');
    // Plot the results and report whether the drone landed.
    drawTrajectory(data.time_s,data.altitude_m);
    $('#simulation-result').textContent=data.landed ? `Ground contact detected at ${fmt(data.time_s.at(-1),2)} s.` : `Simulation completed through ${fmt(data.time_s.at(-1),2)} s.`;
  } catch (errorValue) {
    // Show errors beside the simulation controls.
    error.textContent=errorValue.message;
  }
  finally { button.disabled=false; button.textContent='Run simulation'; }
});

// Show results for the default design when the page loads.
refresh();
