var gateway = `ws://${window.location.hostname}/ws`;
// var gateway = `ws://192.168.1.104/ws`;
var websocket;
var time_last_data = 0;

window.addEventListener('load', onload);

var manual_target_speed;
var spin_duration;
var spin_delay;
var spin_speed;
var manual_mode;

function onload(event) {
    initWebSocket();
}

let automatic_drive_msg = {
    msg: 3,
    spin_duration: 5,
    spin_delay: 120,
    spin_speed: 200,
    manual_mode: 1
}

function initWebSocket() {
    console.log('Trying to open a WebSocket connection…');
    websocket = new WebSocket(gateway);
    websocket.onopen = onOpen;
    websocket.onclose = onClose;
    websocket.onmessage = onMessage;
}

function onOpen(event) {
    console.log('Connection opened');
    getValues();
}

function onClose(event) {
    console.log('Connection closed');
    setTimeout(initWebSocket, 2000);
}

function powerOn(){
    websocket.send(JSON.stringify({ msg: 0 }));
    // websocket.send("powerOn");
}

async function smoke() {
    websocket.send(JSON.stringify({ msg: 1 }));
}

function getValues(){
    websocket.send(JSON.stringify({ msg: 2 }));
}

function updateAutomaticDriveValues() {
    automatic_drive_msg["spin_delay"] = spin_delay;
    automatic_drive_msg["spin_duration"] = spin_duration;
    automatic_drive_msg["spin_speed"] = spin_speed;
    automatic_drive_msg["manual_mode"] = manual_mode;
    
    websocket.send(JSON.stringify(automatic_drive_msg));
}

function updateSpeedManual(element) {
    var sliderValue = document.getElementById(element.id).value;
    document.getElementById("sliderValue1").innerHTML = sliderValue;
    
    websocket.send(JSON.stringify({ 
        msg: 4,
        speed: sliderValue
    }));
}

async function stop() {
    document.getElementById("slider1").value = 0;
    document.getElementById("sliderValue1").innerHTML = 0;
    websocket.send(JSON.stringify({ msg: 5 }));
}

function updateSpinDelay(element) { 
    var sliderValue = document.getElementById(element.id).value;
    document.getElementById("sliderValue2").innerHTML = sliderValue;

    spin_delay = sliderValue;
}

function updateSpinDuration(element) { 
    var sliderValue = document.getElementById(element.id).value;
    document.getElementById("sliderValue3").innerHTML = sliderValue;

    spin_duration = sliderValue;
}

function updateSpinSpeed(element) { 
    var sliderValue = document.getElementById(element.id).value;
    document.getElementById("sliderValue4").innerHTML = sliderValue;

    spin_speed = sliderValue;
}

function updateMode(element) {
    var mode_bool = document.getElementById(element.id).checked;
    if (mode_bool) {
        manual_mode = 1;
    } else {
        manual_mode = 0;
    }
    console.log(manual_mode);

    updateAutomaticDriveValues();
}

function onMessage(event) {
    var myObj = JSON.parse(event.data);

    if ('timestamp' in myObj) {
        var time_this_data = myObj["timestamp"];
        var time_elapsed = time_this_data - time_last_data;

        document.getElementById("timestamp").innerHTML = time_elapsed;
        document.getElementById("speed_r").innerHTML = myObj["speed-r"];
        document.getElementById("board_temp").innerHTML = myObj["board_temp"];

        time_last_data = time_this_data;
    } else {
        manual_target_speed =  myObj["sliderValue1"];
        spin_duration = myObj["spin_duration"];
        spin_delay = myObj["spin_delay"];
        spin_speed = myObj["spin_speed"];
        manual_mode = myObj["manual_mode"];
        
        document.getElementById("slider1").value = manual_target_speed;
        document.getElementById("sliderValue1").innerHTML = manual_target_speed;
        document.getElementById("slider2").value = spin_duration;
        document.getElementById("sliderValue2").innerHTML = spin_duration;
        document.getElementById("slider3").value = spin_delay;
        document.getElementById("sliderValue3").innerHTML = spin_delay;
        document.getElementById("slider4").value = spin_speed;
        document.getElementById("sliderValue4").innerHTML = spin_speed;

        document.getElementById("check1").checked = manual_mode;
    }
}



