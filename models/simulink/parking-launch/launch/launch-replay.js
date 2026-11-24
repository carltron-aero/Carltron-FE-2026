"use strict";

const evidence = window.launchEvidence;
const selector = document.getElementById("pair");
const slider = document.getElementById("time");
const clock = document.getElementById("clock");
const values = document.getElementById("values");
const outcome = document.getElementById("outcome");
const duty = document.getElementById("duty");
const optical = document.getElementById("optical");
const colors = ["#416581", "#08735f"];
const modelColor = "#866126";
const duration = Number(slider.max) / 1000;

function lastValue(rows, time) {
    const sample = rows.findLast(row => row[0] <= time);
    return sample ? sample[1] : null;
}

function format(value, measurementUnit) {
    if (value === null) return "—";
    const digits = measurementUnit === "ms" ? 0 : 1;
    return value.toFixed(digits) + " " + measurementUnit;
}

function plot(canvas, options) {
    const {units, ticks, threshold, arms, cursor, samples} = options;
    const {width, height} = canvas.getBoundingClientRect();
    const scale = window.devicePixelRatio || 1;
    canvas.width = Math.round(width * scale);
    canvas.height = Math.round(height * scale);
    const ctx = canvas.getContext("2d");
    ctx.setTransform(scale, 0, 0, scale, 0, 0);
    const left = 42;
    const right = width - 13;
    const top = 12;
    const bottom = height - 35;
    const lo = ticks[0];
    const hi = ticks.at(-1);
    const x = time => left + time * (right - left) / duration;
    const y = value => bottom - (value - lo) * (bottom - top) / (hi - lo);

    function line(x1, y1, x2, y2, color, dashed = false) {
        ctx.beginPath();
        ctx.strokeStyle = color;
        ctx.lineWidth = 1;
        ctx.setLineDash(dashed ? [4, 4] : []);
        ctx.moveTo(x1, y1);
        ctx.lineTo(x2, y2);
        ctx.stroke();
        ctx.setLineDash([]);
    }

    function dot(time, value, color, radius, outline = false) {
        ctx.beginPath();
        ctx.arc(x(time), y(value), radius, 0, Math.PI * 2);
        ctx.fillStyle = outline ? "#fff" : color;
        ctx.fill();
        if (outline) {
            ctx.strokeStyle = color;
            ctx.lineWidth = 1.6;
            ctx.stroke();
        }
    }

    ctx.fillStyle = "#425950";
    ctx.font = "12px Segoe UI, sans-serif";
    ctx.textAlign = "right";
    for (const tick of ticks) {
        line(left, y(tick), right, y(tick), "#d9e2dc");
        ctx.fillText(String(tick), left - 7, y(tick) + 4);
    }
    ctx.textAlign = "center";
    for (const fraction of [0, .2, .4, .6, .8, 1]) {
        const time = duration * fraction;
        line(x(time), bottom, x(time), bottom + 4, "#899992");
        ctx.fillText(String(Math.round(time * 1000)), x(time), bottom + 16);
    }
    ctx.fillText("Time (ms)", (left + right) / 2, height - 4);

    ctx.save();
    ctx.beginPath();
    ctx.rect(left, top, right - left, bottom - top);
    ctx.clip();
    line(left, y(threshold), right, y(threshold), modelColor, true);
    for (const [index, arm] of arms.entries()) {
        const records = arm[units];
        const color = colors[index];
        if (samples) {
            line(x(arm.predictionS), top, x(arm.predictionS), bottom, color, true);
        }
        ctx.beginPath();
        ctx.strokeStyle = color;
        ctx.lineWidth = 2;
        records.forEach(([time, value], at) => {
            if (at === 0) {
                ctx.moveTo(x(time), y(value));
                return;
            }
            if (!samples) ctx.lineTo(x(time), y(records[at - 1][1]));
            ctx.lineTo(x(time), y(value));
        });
        ctx.stroke();
        if (samples) {
            for (const [time, value] of records) {
                dot(time, value, color, time === arm.motionS ? 5 : 2.2, time === arm.motionS);
            }
        }
    }
    line(x(cursor), top, x(cursor), bottom, "#465950");
    ctx.restore();
}

function update() {
    const pair = evidence.pairs[Number(selector.value)];
    const timeMs = Number(slider.value);
    const cursor = timeMs / 1000;
    const arms = pair.arms;
    const outcomeText = format(pair.earlierMs, "ms") + " earlier with preload";
    if (outcome.textContent !== outcomeText) outcome.textContent = outcomeText;
    clock.value = format(timeMs, "ms");
    slider.setAttribute("aria-valuetext", clock.value);

    const rows = [
        ["Measured time to 5 mm", arms.map(arm => format(1000 * arm.motionS, "ms"))],
        ["Duty model prediction", arms.map(arm => format(1000 * arm.predictionS, "ms"))],
        ["Applied duty at cursor", arms.map(arm => format(lastValue(arm.duty, cursor), "%"))],
        ["Optical travel at cursor", arms.map(arm => format(lastValue(arm.optical, cursor), "mm"))],
        ["Settled lane-stop error", arms.map(arm => format(arm.stopErrorMm, "mm"))],
        ["Settled bay-mouth clearance", arms.map(arm => format(arm.clearanceMm, "mm"))],
    ];
    values.replaceChildren(...rows.map(([label, series]) => {
        const row = document.createElement("tr");
        const heading = document.createElement("th");
        heading.scope = "row";
        heading.textContent = label;
        row.append(heading);
        for (const text of series) {
            const cell = document.createElement("td");
            cell.textContent = text;
            row.append(cell);
        }
        return row;
    }));

    const maximumDuty = Math.max(...arms.flatMap(arm => arm.duty.map(row => row[1])));
    const topDuty = Math.max(40, Math.ceil(maximumDuty / 10) * 10);
    plot(duty, {units: "duty", ticks: [0, 10, 20, 30, topDuty], threshold: evidence.thresholdPercent,
        arms, cursor, samples: false});
    plot(optical, {units: "optical", ticks: [-5, 0, 5, 20, 40], threshold: 5,
        arms, cursor, samples: true});
}

selector.addEventListener("change", update);
slider.addEventListener("input", update);
window.addEventListener("resize", update);
update();
