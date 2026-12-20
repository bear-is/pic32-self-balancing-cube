(function () {
'use strict';
const { V, Q, FW, Sim } = window.CubeSim;
const $ = id => document.getElementById(id);
const css = n => getComputedStyle(document.documentElement).getPropertyValue(n).trim();
const EMBED = /[?&]embed\b/.test(location.search);
if (EMBED) document.body.classList.add('embed');

// Hardware model used for the website (same numbers as the full simulator's defaults)
const HW = { plaDensity: 1.1, massMotor: 0.110, massBattery: 0.085, massElec: 0.060, screwsPerWheel: 24, screwGrams: 3.35,
             kv_rpm: 600, rMotor: 2.0, vbat: 12.29, comOffsetMode: 'partsA' };
const readHw = () => HW;
let sim = new Sim(HW);
function showMass() {}
