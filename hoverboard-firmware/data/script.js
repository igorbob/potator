var gateway = `ws://${window.location.hostname}/ws`;
// var gateway = `ws://192.168.1.104/ws`;
var websocket;
var time_last_data = 0;

window.addEventListener('load', onload);

const kpSlider = document.getElementById('kp_slider');
const kiSlider = document.getElementById('ki_slider');
const kdSlider = document.getElementById('kd_slider');

const kpVal = document.getElementById('kp_val');
const kiVal = document.getElementById('ki_val');
const kdVal = document.getElementById('kd_val');

const velFilterSlider = document.getElementById('vel_filter_slider');
const torqueMaxSlider = document.getElementById('torque_max_slider');
const velMaxSlider = document.getElementById('vel_max_slider');

const velFilterVal = document.getElementById('vel_filter_val');
const torqueMaxVal = document.getElementById('torque_max_val');
const velMaxVal = document.getElementById('vel_max_val');

var manual_target_speed;

function onload(event) {
    initWebSocket();
}

function initWebSocket() {
    console.log('Trying to open a WebSocket connection…');
    websocket = new WebSocket(gateway);
    websocket.binaryType = "arraybuffer"
    websocket.onopen = onOpen;
    websocket.onclose = onClose;
    websocket.onmessage = onMessage;
}

function onOpen(event) {
    console.log('Connection opened');
    // getValues();
}

function onClose(event) {
    console.log('Connection closed');
    setTimeout(initWebSocket, 2000);
}

function updateSpeedManual(element) {
    var sliderValue = document.getElementById(element.id).value;
    document.getElementById("sliderValue1").innerHTML = sliderValue;
    
    websocket.send(JSON.stringify({ 
        msg: 4,
        speed: sliderValue
    }));
}

function sendPIDTuning() {
  kpVal.innerText = parseFloat(kpSlider.value).toFixed(3);
  kiVal.innerText = parseFloat(kiSlider.value).toFixed(3);
  kdVal.innerText = parseFloat(kdSlider.value).toFixed(3);

  velFilterVal.innerText = parseFloat(velFilterSlider.value).toFixed(2);
  torqueMaxVal.innerText = parseInt(torqueMaxSlider.value);
  velMaxVal.innerText    = parseInt(velMaxSlider.value);

  const payload = {
    msg: 6,
    kp: parseFloat(kpSlider.value),
    ki: parseFloat(kiSlider.value),
    kd: parseFloat(kdSlider.value),
    vel_filter: parseFloat(velFilterSlider.value),
    torque_max: parseInt(torqueMaxSlider.value),
    vel_max:    parseInt(velMaxSlider.value)
  };

  if (websocket && websocket.readyState === WebSocket.OPEN) {
    websocket.send(JSON.stringify(payload));
  }
}

async function stop() {
    document.getElementById("slider1").value = 0;
    document.getElementById("sliderValue1").innerHTML = 0;
    websocket.send(JSON.stringify({ msg: 5 }));
}


function onMessage(event) {
    const d = new DataView(event.data);

    let offset = 0;

    const timestamp = d.getUint32(offset, true); offset += 4;
    const angle     = d.getUint16(offset, true); offset += 2;
    const velocity  = d.getInt16(offset, true);  offset += 2;

    const b0_sr     = d.getInt16(offset, true); offset += 2;
    const b0_sl     = d.getInt16(offset, true); offset += 2;
    const b0_volt    = d.getUint16(offset, true); offset += 2;
    const b0_temp   = d.getInt16(offset, true); offset += 2;

    const b1_sr     = d.getInt16(offset, true); offset += 2;
    const b1_sl     = d.getInt16(offset, true); offset += 2;
    const b1_volt    = d.getUint16(offset, true); offset += 2;
    const b1_temp   = d.getInt16(offset, true); offset += 2;

    document.getElementById("timestamp").innerHTML = timestamp - time_last_data;
    time_last_data = timestamp;

    document.getElementById("rot_angle").innerHTML = angle;

    document.getElementById("live_velocity").innerHTML = velocity + " ticks/s";

    document.getElementById("b0_speed_r").innerHTML = b0_sr;
    document.getElementById("b0_speed_l").innerHTML = b0_sl;
    document.getElementById("b0_volt").innerHTML = (b0_volt / 10).toFixed(1) + " V";
    document.getElementById("b0_temp").innerHTML = (b0_temp / 10).toFixed(1) + " °C";

    document.getElementById("b1_speed_r").innerHTML = b1_sr;
    document.getElementById("b1_speed_l").innerHTML = b1_sl;
    document.getElementById("b1_volt").innerHTML = (b1_volt / 10).toFixed(1) + " V";
    document.getElementById("b1_temp").innerHTML = (b1_temp / 10).toFixed(1) + " °C";
}

kpSlider.addEventListener('input', sendPIDTuning);
kiSlider.addEventListener('input', sendPIDTuning);
kdSlider.addEventListener('input', sendPIDTuning);
velFilterSlider.addEventListener('input', sendPIDTuning);
torqueMaxSlider.addEventListener('input', sendPIDTuning);
velMaxSlider.addEventListener('input',    sendPIDTuning);
