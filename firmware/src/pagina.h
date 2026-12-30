#pragma once
#include <Arduino.h>

// Pagina del panel. Autocontenida, sin CDN ni fuentes externas (en modo AP no hay internet).
// API que espera.
//   GET  /api/estado  -> {"c":cuentas,"p":ppfd o null,"b":brillo aplicado,"u":brillo manual,"r":referencia,"s":1 si el sensor no lee,
//                         "m":1 manual,"e":1 encendida,"k":color 0-3,"a":alcance 0-2,"i":indice,"g":ganancia,"x":1 saturado,
//                         "n":sesion,"d0":dia de inicio (dias desde 1970, 0 sin fecha),"dd":dia del ensayo (-1 sin hora),"h":[13 canales]}
//   POST /api/manual?m=0              -> vuelve a automatico
//   POST /api/manual?m=1&e&k&a&i&b    -> prueba manual (encendida, color, alcance, indice, brillo)
//   POST /api/ref?v=N                 -> fija la referencia
//   POST /api/hora?t=epoch            -> hora del navegador
//   POST /api/sesion                  -> abre una sesion nueva del registro (no borra nada)
//   GET  /datos.csv                   -> registro de la sesion actual
//   GET  /datos.csv?todo=1            -> registro de todas las sesiones
const char PAGINA[] PROGMEM = R"rawliteral(<!doctype html>
<html lang="es"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,viewport-fit=cover">
<meta name="color-scheme" content="light">
<meta name="theme-color" content="#d8f1e1">
<link rel="icon" href="data:,">
<title>Panel de luz</title>
<style>
@property --luz{syntax:'<color>';inherits:true;initial-value:#ff4fa8}
:root{--ink:#16281e;--mu:#587063;--g1:#1f9d63;--g1d:#16774a;--g2:#dcf3e5;--sun:#f5b83d;--am:#8a5a0b;--am2:#fdeec9;--er:#a3261b;--er2:#fde4e1;--ne:#4a5d51;--ne2:#e8eee5;--luz:#ff4fa8;--sh:0 10px 28px rgba(31,109,70,.11),0 1px 3px rgba(31,109,70,.08)}
*{box-sizing:border-box;-webkit-tap-highlight-color:transparent}
::selection{background:var(--g2)}
body{margin:0;min-height:100dvh;color:var(--ink);font:16px/1.4 ui-rounded,"SF Pro Rounded",system-ui,-apple-system,"Segoe UI",Roboto,sans-serif;padding:max(18px,env(safe-area-inset-top)) 16px 40px;background:linear-gradient(180deg,#d3efdf 0,#e6f5e4 40%,#f7f3e3 100%)}
.wrap{max-width:470px;margin:0 auto;display:grid;gap:18px}
.i{fill:none;stroke:currentColor;stroke-width:1.8;stroke-linecap:round;stroke-linejoin:round}
.tags{display:flex;justify-content:center;min-height:32px}
.pill{display:inline-flex;align-items:center;gap:7px;padding:6px 13px;border-radius:999px;font-size:14px;font-weight:650;background:#fff;color:var(--ne);box-shadow:var(--sh);transition:color .25s}
.pill .i{width:17px;height:17px}
.pill.on{color:#1f6b41}.pill.off{color:var(--am)}

/* escena */
.scene{position:relative;border-radius:28px;overflow:hidden;box-shadow:var(--sh);background:linear-gradient(180deg,#d4f0df 0%,#eaf6e2 55%,#fbefd8 100%)}
.scene .dusk{position:absolute;inset:0;background:linear-gradient(180deg,#12303a 0%,#1d4650 60%,#2a5b5f 100%);opacity:0;transition:opacity .9s}
.scene[data-on="0"] .dusk{opacity:1}
.scene svg{position:relative;display:block;width:100%;height:auto}
.glass{stroke:#fff;stroke-opacity:.55;transition:stroke-opacity .9s}
.scene[data-on="0"] .glass{stroke-opacity:.08}
.fade{transition:opacity .7s ease}
.scene[data-on="0"] .fade{opacity:0!important}
.led{fill:#aebcb2;transition:fill .4s,filter .4s}
.led.lit{fill:var(--luz);filter:drop-shadow(0 0 2.5px var(--luz)) drop-shadow(0 0 6px var(--luz))}
.mote{fill:#fff;opacity:0;animation:mote 6s linear infinite}
@keyframes mote{0%{transform:translateY(0);opacity:0}15%{opacity:.85}85%{opacity:.5}100%{transform:translateY(-70px);opacity:0}}
.plant{transform-origin:150px 224px;animation:sway 7s ease-in-out infinite alternate;transition:filter .9s}
.scene[data-on="0"] .plant{filter:saturate(.75) brightness(.82)}
@keyframes sway{from{transform:rotate(-1.3deg)}to{transform:rotate(1.3deg)}}
.pulse{animation:pulse 4.5s ease-in-out infinite}
@keyframes pulse{0%,100%{opacity:1}50%{opacity:.82}}
.brea{animation:brea 5s ease-in-out infinite alternate}
.brea.b2{animation-delay:-2s;animation-duration:6s}
@keyframes brea{from{transform:rotate(-2.5deg)}to{transform:rotate(2.5deg)}}
.scene{--l1:#5cc686;--l2:#2f9a5f;--d:0}
.scene[data-s=low]{--l1:#cbd86f;--l2:#9db44b;--d:20}
.scene[data-s=high]{--l1:#e8cb70;--l2:#c99b3b;--d:-9}
.sl{transition:transform .9s cubic-bezier(.2,.8,.2,1)}
.sl.L{transform:rotate(calc(var(--d)*-1deg))}
.sl.R{transform:rotate(calc(var(--d)*1deg))}
.sl.c{transform-origin:150px 194px}
.sl.t{transform-origin:150px 142px}.sl.t.L{transform:rotate(calc(var(--d)*-.6deg))}.sl.t.R{transform:rotate(calc(var(--d)*.6deg))}
.sl.n{transform-origin:150px 110px}.sl.n.L{transform:rotate(calc(var(--d)*-.3deg))}.sl.n.R{transform:rotate(calc(var(--d)*.3deg))}
.brea{transform-box:view-box}
.sl.c .brea{transform-origin:150px 194px}.sl.t .brea{transform-origin:150px 142px}

/* lectura */
.reading{display:grid;justify-items:center;gap:4px;text-align:center}
#val{font-size:72px;font-weight:700;line-height:1;letter-spacing:-.03em;font-variant-numeric:tabular-nums}
#uni{font-size:15px;color:var(--mu);min-height:21px}
.chip{display:inline-flex;margin-top:10px;padding:8px 18px;border-radius:999px;font-size:15px;font-weight:700;background:#fff;color:var(--ne);box-shadow:var(--sh);transition:background .3s,color .3s}
.chip[data-k=ok]{background:#c9eed7;color:#14663d}
.chip[data-k=warn]{background:#fbe3aa;color:#7a4d06}
.chip[data-k=err]{background:#fde4e1;color:#a3261b}

/* interruptor de modo */
.mode{position:relative;display:grid;grid-template-columns:1fr 1fr;background:#fff;border-radius:20px;padding:5px;box-shadow:var(--sh)}
.mode .th{position:absolute;top:5px;bottom:5px;left:5px;width:calc(50% - 5px);border-radius:15px;background:linear-gradient(135deg,#2bbb7b,#1a8f5b);transition:transform .38s cubic-bezier(.3,.8,.2,1)}
.mode[data-m=man] .th{transform:translateX(100%)}
.mode button{position:relative;z-index:1;height:48px;border:0;background:transparent;font-weight:700;display:flex;gap:9px;align-items:center;justify-content:center;color:var(--mu);cursor:pointer;transition:color .25s}
.mode button .i{width:20px;height:20px}
.mode[data-m=auto] button[data-m=auto],.mode[data-m=man] button[data-m=man]{color:#fff}

/* tarjetas */
.card{background:#fff;border-radius:22px;padding:6px 18px;box-shadow:var(--sh)}
.view[hidden]{display:none}
.view{animation:in .35s ease}
@keyframes in{from{opacity:0;transform:translateY(8px)}to{opacity:1;transform:none}}
.r{display:flex;align-items:center;gap:14px;min-height:68px}
.r+.r{border-top:1px solid #edf3ea}
.tile{width:40px;height:40px;border-radius:13px;display:grid;place-items:center;flex:none}
.tile .i{width:22px;height:22px}
.t-sun{background:#fff0c6;color:#b7791f}.t-tgt{background:#d9f2e3;color:#1f9d63}.t-chart{background:#dbeafb;color:#2f6bcf}.t-tune{background:#ece3fb;color:#6d45c9}
.lb{font-weight:650}
.bar{flex:1;height:11px;border-radius:99px;background:#eaf3e6;overflow:hidden}
#bri{display:block;height:100%;width:0;background:linear-gradient(90deg,#1f9d63,#8bcf4a 70%,#f5b83d);border-radius:99px;transition:width .6s ease}
#bn{min-width:3ch;text-align:right;font-weight:700;font-size:18px;font-variant-numeric:tabular-nums}
.grp{margin-left:auto;display:flex;align-items:center;gap:8px}
.val{min-width:3.2ch;text-align:center;font-size:26px;font-weight:700;font-variant-numeric:tabular-nums}
button{font:inherit;color:inherit}
.sq{appearance:none;border:0;background:#eef6ea;color:var(--g1d);width:44px;height:44px;border-radius:14px;display:grid;place-items:center;cursor:pointer;transition:background .15s,transform .1s}
.sq .i{width:22px;height:22px}
.sq:hover{background:#d9eed9}.sq:active{transform:scale(.94)}
.hd{display:flex;align-items:center;gap:12px;min-height:62px}
.hd b{font-weight:650}
.hd small{margin-left:auto;font-size:13px;color:var(--mu)}
canvas{display:block;width:100%;height:140px;margin-bottom:14px}

/* manual */
.mh{display:flex;align-items:center;gap:12px;min-height:64px;border-bottom:1px solid #edf3ea}
.sw{appearance:none;border:0;margin-left:auto;width:54px;height:32px;border-radius:99px;background:#c6d4ca;position:relative;cursor:pointer;transition:background .25s}
.sw::after{content:"";position:absolute;top:3px;left:3px;width:26px;height:26px;border-radius:50%;background:#fff;box-shadow:0 1px 3px rgba(0,0,0,.2);transition:transform .25s}
.sw[aria-checked=true]{background:var(--g1)}
.sw[aria-checked=true]::after{transform:translateX(22px)}
.fan{display:grid;grid-template-columns:repeat(3,1fr);gap:8px;padding:14px 0}
.fan button{appearance:none;border:0;background:#f3f8f1;border-radius:16px;height:66px;display:flex;flex-direction:column;align-items:center;justify-content:center;gap:5px;font-size:13px;font-weight:650;color:var(--mu);cursor:pointer;transition:background .2s,color .2s}
.fan button .i{width:22px;height:22px}
.fan button[aria-selected=true]{background:var(--g1);color:#fff}
.pane{display:grid;gap:14px;padding:2px 0 18px;animation:in .3s ease}
.pane[hidden]{display:none}
.tiles{display:grid;grid-template-columns:1fr 1fr;gap:10px}
.tiles button{display:flex;align-items:center;gap:12px;height:62px;border-radius:16px;border:2px solid transparent;background:#f3f8f1;font-weight:650;padding:0 14px;cursor:pointer;transition:border-color .2s,background .2s,box-shadow .2s}
.tiles i{width:26px;height:26px;border-radius:50%;background:var(--c);box-shadow:0 0 12px color-mix(in srgb,var(--c) 65%,transparent)}
.tiles button[aria-pressed=true]{border-color:var(--c);background:#fff;box-shadow:0 0 0 4px color-mix(in srgb,var(--c) 16%,transparent)}
.seg{display:flex;gap:4px;background:#eef4eb;padding:4px;border-radius:15px}
.seg button{flex:1;min-height:44px;border:0;border-radius:11px;background:transparent;font-weight:650;cursor:pointer;color:var(--mu);transition:background .15s,color .15s}
.seg button[aria-pressed=true]{background:#fff;color:var(--g1d);box-shadow:0 1px 4px rgba(31,109,70,.18)}
.step{display:flex;align-items:center;justify-content:space-between;gap:10px}
.step[hidden]{display:none}
.step small{font-size:14px;color:var(--mu);font-weight:500}
.big{display:flex;align-items:baseline;justify-content:center;gap:6px;font-size:44px;font-weight:700;font-variant-numeric:tabular-nums}
.big small{font-size:15px;color:var(--mu);font-weight:500}
input[type=range]{-webkit-appearance:none;appearance:none;width:100%;height:32px;background:transparent;margin:0}
input[type=range]::-webkit-slider-runnable-track{height:10px;border-radius:99px;background:linear-gradient(90deg,#1f9d63,#f5b83d var(--p,50%),#eaf3e6 var(--p,50%))}
input[type=range]::-webkit-slider-thumb{-webkit-appearance:none;width:28px;height:28px;border-radius:50%;background:#fff;border:3px solid var(--g1);margin-top:-9px;box-shadow:0 2px 6px rgba(0,0,0,.18)}
input[type=range]::-moz-range-track{height:10px;border-radius:99px;background:#eaf3e6}
input[type=range]::-moz-range-progress{height:10px;border-radius:99px;background:var(--g1)}
input[type=range]::-moz-range-thumb{width:24px;height:24px;border-radius:50%;background:#fff;border:3px solid var(--g1)}
.sens{display:flex;align-items:flex-end;gap:5px;height:92px}
.sens div{flex:1;border-radius:6px 6px 3px 3px;min-height:3px;transition:height .5s ease}
.mini{display:flex;justify-content:space-between;font-size:13px;color:var(--mu)}
.sb{padding:2px 0 16px}.sl{display:flex;gap:5px;margin:6px 0 10px}.sl span{flex:1;text-align:center;font-size:9px;font-weight:650;color:var(--mu)}
.dl{display:flex;align-items:center;justify-content:center;gap:10px;height:56px;border-radius:18px;background:linear-gradient(135deg,#2bbb7b,#1a8f5b);color:#fff;font-weight:700;text-decoration:none;box-shadow:0 8px 20px rgba(31,157,99,.28);transition:transform .1s,box-shadow .15s}
.dl:hover{box-shadow:0 10px 24px rgba(31,157,99,.36)}.dl:active{transform:scale(.98)}
.dl .i{width:22px;height:22px}
.acc{display:flex;gap:10px;padding:2px 0 16px}
.acc a,.acc button{flex:1;height:46px;border:0;border-radius:14px;background:#eef6ea;color:var(--g1d);font-weight:650;display:flex;align-items:center;justify-content:center;text-decoration:none;cursor:pointer;transition:background .15s}
.acc a:hover,.acc button:hover{background:#d9eed9}
button:focus-visible,.dl:focus-visible,input:focus-visible{outline:3px solid #7cc79b;outline-offset:2px}
@media(prefers-reduced-motion:reduce){*{animation:none!important;transition:none!important}}
</style></head><body>
<svg width="0" height="0" style="position:absolute" aria-hidden="true">
<symbol id="sun" viewBox="0 0 24 24"><circle cx="12" cy="12" r="4"/><path d="M12 2v2M12 20v2M4.9 4.9l1.4 1.4M17.7 17.7l1.4 1.4M2 12h2M20 12h2M4.9 19.1l1.4-1.4M17.7 6.3l1.4-1.4"/></symbol>
<symbol id="tgt" viewBox="0 0 24 24"><circle cx="12" cy="12" r="9"/><circle cx="12" cy="12" r="4.5"/></symbol>
<symbol id="wifi" viewBox="0 0 24 24"><path d="M5 12.5a10 10 0 0 1 14 0M8.5 16a5 5 0 0 1 7 0M12 19.5h.01"/></symbol>
<symbol id="chart" viewBox="0 0 24 24"><path d="M4 19V5M4 19h16M8 15l3-4 3 2 5-6"/></symbol>
<symbol id="dl" viewBox="0 0 24 24"><path d="M12 4v11m0 0l-4-4m4 4l4-4M5 20h14"/></symbol>
<symbol id="mn" viewBox="0 0 24 24"><path d="M6 12h12"/></symbol>
<symbol id="pl" viewBox="0 0 24 24"><path d="M12 6v12M6 12h12"/></symbol>
<symbol id="tune" viewBox="0 0 24 24"><path d="M4 8h9M17 8h3M4 16h3M11 16h9"/><circle cx="15" cy="8" r="2"/><circle cx="9" cy="16" r="2"/></symbol>
<symbol id="loop" viewBox="0 0 24 24"><path d="M4 12a8 8 0 0 1 14-5.3M20 4v4h-4M20 12a8 8 0 0 1-14 5.3M4 20v-4h4"/></symbol>
<symbol id="drop" viewBox="0 0 24 24"><path d="M12 3c3 4 6 7 6 11a6 6 0 0 1-12 0c0-4 3-7 6-11z"/></symbol>
<symbol id="grid" viewBox="0 0 24 24"><path d="M4 4h6v6H4zM14 4h6v6h-6zM4 14h6v6H4zM14 14h6v6h-6z"/></symbol>
<symbol id="pulse" viewBox="0 0 24 24"><path d="M3 12h4l3-8 4 16 3-8h4"/></symbol>
</svg>

<div class="wrap">
<div class="tags"><span class="pill on" id="net" role="status"><svg class="i"><use href="#wifi"/></svg><span id="nt">Conectado</span></span></div>

<section class="scene" id="scene" data-on="1" data-s="ok">
<div class="dusk"></div>
<svg viewBox="0 0 300 300" aria-label="Plántula bajo la lámpara">
<defs>
<linearGradient id="bm" x1="0" y1="0" x2="0" y2="1"><stop offset="0" style="stop-color:var(--luz);stop-opacity:.45"/><stop offset="1" style="stop-color:var(--luz);stop-opacity:0"/></linearGradient>
<filter id="bl" x="-30%" y="-10%" width="160%" height="120%"><feGaussianBlur stdDeviation="6"/></filter>
<radialGradient id="gl" cx="50%" cy="62%" r="55%"><stop offset="0" style="stop-color:var(--luz);stop-opacity:.26"/><stop offset="1" style="stop-color:var(--luz);stop-opacity:0"/></radialGradient>
<linearGradient id="lf" x1="0" y1="0" x2="1" y2="1"><stop offset="0" style="stop-color:var(--l1)"/><stop offset="1" style="stop-color:var(--l2)"/></linearGradient>
<linearGradient id="pot" x1="0" y1="0" x2="1" y2="0"><stop offset="0" stop-color="#e0a070"/><stop offset=".55" stop-color="#cb8656"/><stop offset="1" stop-color="#a96d41"/></linearGradient>
<linearGradient id="wood" x1="0" y1="0" x2="0" y2="1"><stop offset="0" stop-color="#d9a877"/><stop offset="1" stop-color="#b5814f"/></linearGradient>
<linearGradient id="stem" x1="0" y1="1" x2="0" y2="0"><stop offset="0" stop-color="#3f9a63"/><stop offset="1" stop-color="#6cc58a"/></linearGradient>
<g id="cot"><path d="M150 194C172 180 204 178 222 192C204 208 172 208 150 194Z" fill="url(#lf)"/><path d="M152 194C176 192 200 192 214 192" fill="none" stroke="#fff" stroke-opacity=".35" stroke-width="1.2" stroke-linecap="round"/></g>
<g id="tru"><path d="M150 144C156 126 176 112 200 108C218 106 234 114 242 126C234 142 220 156 200 162C178 166 158 160 150 144Z" fill="url(#lf)"/><path d="M152 144C180 138 210 130 236 124" fill="none" stroke="#fff" stroke-opacity=".35" stroke-width="1.2" stroke-linecap="round"/></g>
<g id="nw"><path d="M150 110C158 98 172 94 182 98C178 110 164 116 150 110Z" fill="url(#lf)"/></g>
</defs>

<!-- fondo de invernadero -->
<g class="glass" fill="none" stroke-width="1.2"><path d="M60 0V287M120 0V287M180 0V287M240 0V287M0 92H300M0 190H300"/></g>
<rect width="300" height="300" fill="url(#gl)" class="fade" id="glow"/>
<g id="bg" class="fade">
<polygon id="beam" class="pulse" points="58,46 242,46 276,262 24,262" fill="url(#bm)" filter="url(#bl)"/>
<polygon id="core" points="100,46 200,46 214,262 86,262" fill="url(#bm)" opacity=".5" filter="url(#bl)"/>
</g>
<g class="fade" id="motes">
<circle class="mote" cx="120" cy="230" r="1.6" style="animation-delay:0s"/><circle class="mote" cx="176" cy="240" r="1.2" style="animation-delay:-1.4s"/><circle class="mote" cx="140" cy="215" r="1.4" style="animation-delay:-2.8s"/><circle class="mote" cx="196" cy="225" r="1.1" style="animation-delay:-4s"/><circle class="mote" cx="104" cy="245" r="1.3" style="animation-delay:-5s"/>
</g>

<ellipse cx="150" cy="288" rx="52" ry="5" fill="#000" opacity=".18"/>
<g class="plant">
<path d="M150 226C150 190 146 150 150 108" fill="none" stroke="url(#stem)" stroke-width="5.5" stroke-linecap="round"/>
<g class="sl R c"><g class="brea"><use href="#cot"/></g></g>
<g class="sl L c"><g class="brea b2"><use href="#cot" transform="translate(300 0) scale(-1 1)"/></g></g>
<g class="sl R t"><g class="brea b2"><use href="#tru"/></g></g>
<g class="sl L t"><g class="brea"><use href="#tru" transform="translate(300 0) scale(-1 1)"/></g></g>
<g class="sl R n"><use href="#nw"/></g>
<g class="sl L n"><use href="#nw" transform="translate(300 0) scale(-1 1)"/></g>
<circle cx="150" cy="106" r="3.2" fill="#8bd6a3"/>
</g>
<polygon id="tint" class="fade" points="58,46 242,46 276,262 24,262" style="fill:var(--luz);mix-blend-mode:soft-light" opacity=".22"/>

<path d="M104 236H196L188 280Q187 287 180 287H120Q113 287 112 280Z" fill="url(#pot)"/>
<rect x="98" y="222" width="104" height="16" rx="8" fill="#d99c6b"/>
<rect x="98" y="222" width="104" height="5" rx="2.5" fill="#fff" opacity=".25"/>
<ellipse cx="150" cy="224" rx="46" ry="4" fill="#6a4a36"/>
<rect x="0" y="287" width="300" height="13" fill="url(#wood)"/>
<rect x="0" y="287" width="300" height="2.5" fill="#fff" opacity=".35"/>

<g stroke="#b9c9bc" stroke-width="1.4" stroke-linecap="round"><line x1="82" y1="-4" x2="82" y2="26"/><line x1="218" y1="-4" x2="218" y2="26"/></g>
<rect x="50" y="24" width="200" height="22" rx="11" fill="#d5e1d7"/>
<rect x="50" y="24" width="200" height="7" rx="3.5" fill="#fff" opacity=".45"/>
<g id="leds"></g>
</svg>
</section>

<section class="reading">
<div id="val">--</div>
<div id="uni"></div>
<span class="chip" id="chip" data-k="">Conectando</span>
</section>

<div class="mode" id="mode" data-m="auto" role="tablist">
<i class="th"></i>
<button data-m="auto" role="tab"><svg class="i"><use href="#loop"/></svg>Automático</button>
<button data-m="man" role="tab"><svg class="i"><use href="#tune"/></svg>Manual</button>
</div>

<div class="view" id="vAuto">
<section class="card">
<div class="r"><span class="tile t-sun"><svg class="i"><use href="#sun"/></svg></span><span class="lb">Brillo</span><div class="bar"><i id="bri"></i></div><b id="bn">0</b></div>
<div class="r"><span class="tile t-tgt"><svg class="i"><use href="#tgt"/></svg></span><span class="lb">Setpoint</span>
<div class="grp"><button class="sq" id="rm" aria-label="bajar setpoint"><svg class="i"><use href="#mn"/></svg></button><span class="val" id="ref">100</span><button class="sq" id="rp" aria-label="subir setpoint"><svg class="i"><use href="#pl"/></svg></button></div></div>
</section>
</div>

<div class="view" id="vMan" hidden>
<section class="card">
<div class="mh"><span class="tile t-tune"><svg class="i"><use href="#tune"/></svg></span><span class="lb">Encendida</span><button class="sw" id="sw" role="switch" aria-checked="true" aria-label="encendida"></button></div>
<div class="fan" id="fan" role="tablist">
<button data-p="col" aria-selected="true"><svg class="i"><use href="#drop"/></svg>Color</button>
<button data-p="ale" aria-selected="false"><svg class="i"><use href="#grid"/></svg>Alcance</button>
<button data-p="bri" aria-selected="false"><svg class="i"><use href="#sun"/></svg>Brillo</button>
</div>
<div class="pane" data-p="col">
<div class="tiles" id="cols">
<button data-c="mix" aria-pressed="true" style="--c:#ff4fa8"><i></i>Mezcla</button>
<button data-c="rojo" aria-pressed="false" style="--c:#ff3d3d"><i></i>Rojo</button>
<button data-c="verde" aria-pressed="false" style="--c:#27c46b"><i></i>Verde</button>
<button data-c="azul" aria-pressed="false" style="--c:#3d6bff"><i></i>Azul</button>
</div></div>
<div class="pane" data-p="ale" hidden>
<div class="seg" id="scp"><button data-s="all" aria-pressed="true">Todos</button><button data-s="mod" aria-pressed="false">Módulo</button><button data-s="led" aria-pressed="false">LED</button></div>
<div class="step" id="stp" hidden><button class="sq" id="im" aria-label="anterior"><svg class="i"><use href="#mn"/></svg></button><span class="big"><span id="idx">1</span><small id="of">de 4</small></span><button class="sq" id="ip" aria-label="siguiente"><svg class="i"><use href="#pl"/></svg></button></div>
</div>
<div class="pane" data-p="bri" hidden>
<div class="big"><span id="rb">170</span><small>de 255</small></div>
<input type="range" id="rs" min="0" max="255" value="170" aria-label="brillo manual">
</div>
</section>
</div>

<section class="card">
<div class="hd"><span class="tile t-chart"><svg class="i"><use href="#pulse"/></svg></span><b>Sensor</b></div>
<div class="sb"><div class="sens" id="sens"></div><div class="sl" id="sl"></div>
<div class="mini"><span id="gan">Ganancia</span><span id="sat">Sin saturación</span></div></div>
</section>

<section class="card">
<div class="hd"><span class="tile t-chart"><svg class="i"><use href="#chart"/></svg></span><b>Historial</b><small id="hu">cuentas</small></div>
<canvas id="g" aria-label="historial"></canvas>
</section>

<section class="card">
<div class="hd"><span class="tile t-tgt"><svg class="i"><use href="#dl"/></svg></span><b>Registro</b><small id="ses">Sesión</small></div>
<div class="acc"><a href="/datos.csv?todo=1" download>Descargar todo</a><button id="ns">Nueva sesión</button></div>
</section>
<a class="dl" href="/datos.csv" download><svg class="i"><use href="#dl"/></svg>Descargar sesión actual</a>
</div>

<script>
const $=i=>document.getElementById(i),MIN=20,MAX=120,N=300;
const CK=['mix','rojo','verde','azul'],AL=['all','mod','led'];
const COL={mix:'#ff4fa8',rojo:'#ff3d3d',verde:'#27c46b',azul:'#3d6bff'};
const CH=[['F1',405,'#7c3aed'],['F2',425,'#6d4aff'],['F3',450,'#3b6bff'],['F4',475,'#16a6d6'],['F5',550,'#3fbf6a'],['F6',640,'#ff6a3d'],['F7',690,'#d6264b'],['F8',745,'#8c1d3a'],['FZ',450,'#3b82f6'],['FY',555,'#8bc34a'],['FXL',600,'#ff9f1a'],['NIR',855,'#9a7b7b'],['CLR',0,'#94a3b8']];
const S={auto:true,on:true,col:'mix',scope:'all',idx:1,bri:170,ref:100};
const POST={method:'POST',headers:{'X-Req':'1'}};
let H=[],D=null,tAct=0,tm=0,tr=0,hora=false;

const leds=$('leds'),sens=$('sens');
for(let m=0;m<4;m++)for(let k=0;k<7;k++){
  const c=document.createElementNS('http://www.w3.org/2000/svg','circle');
  c.setAttribute('cx',60+m*48+k*6);c.setAttribute('cy',35);c.setAttribute('r',2.3);c.setAttribute('class','led');
  leds.appendChild(c);
}
CH.forEach(([n,w,c])=>{const d=document.createElement('div');d.style.background=c;d.title=n+(w?' '+w+' nm':'');sens.appendChild(d);const s=document.createElement('span');s.textContent=n;$('sl').appendChild(s)});

const maxIdx=()=>S.scope==='mod'?4:28;
function lit(i){
  if(!S.on)return false;
  if(S.auto||S.scope==='all')return true;
  return S.scope==='mod'?Math.floor(i/7)===S.idx-1:i===S.idx-1;
}
function pinta(id,attr,val,prop){[...$(id).children].forEach(b=>b.setAttribute(prop||'aria-pressed',b.dataset[attr]===val))}
function rango(){const r=$('rs');r.style.setProperty('--p',(r.value/255*100)+'%');$('rb').textContent=r.value}

function uiDesdeS(){
  $('mode').dataset.m=S.auto?'auto':'man';
  $('vAuto').hidden=!S.auto;$('vMan').hidden=S.auto;
  $('sw').setAttribute('aria-checked',S.on);
  pinta('cols','c',S.col);pinta('scp','s',S.scope);
  $('stp').hidden=S.scope==='all';$('idx').textContent=S.idx;$('of').textContent='de '+maxIdx();
  $('rs').value=S.bri;rango();$('ref').textContent=S.ref;
}

function beamPoly(){
  const on=[...Array(28).keys()].filter(lit);
  if(!on.length)return;
  const x=i=>60+Math.floor(i/7)*48+(i%7)*6;
  const a=x(on[0])-3,b=x(on[on.length-1])+3,w=b-a,e=Math.max(22,w*.16);
  const P=(a,b,e)=>`${a},46 ${b},46 ${b+e},262 ${a-e},262`;
  $('beam').setAttribute('points',P(a,b,e+14));$('tint').setAttribute('points',P(a,b,e+14));
  const cx=(a+b)/2,hw=Math.max(5,w*.28);
  $('core').setAttribute('points',P(cx-hw,cx+hw,e*.6+8));
}

function vista(d){
  if(!d)return;
  const cal=d.p!==null,sc=$('scene');
  const b=S.auto?d.b:(S.on?S.bri:0);
  sc.style.setProperty('--luz',COL[S.auto?'mix':S.col]);
  sc.dataset.on=b>0?'1':'0';
  [...leds.children].forEach((c,i)=>c.classList.toggle('lit',lit(i)&&b>0));
  beamPoly();
  const lvl=.25+.75*b/255;
  $('bg').style.opacity=lvl;$('glow').style.opacity=lvl;$('tint').style.opacity=.22*lvl;
  const v=cal?d.p:d.c;
  let s='ok',t='Sin calibrar',k='';
  if(b===0)t=(S.auto&&d.f===0)?'Periodo de oscuridad':'Apagada';
  else if(d.s){t='Sensor sin lectura';k='err'}
  else if(cal){
    if(Math.abs(v-S.ref)<=S.ref*.1){t='Luz en rango';k='ok'}
    else if(v<S.ref){s='low';t='Luz baja';k='warn'}
    else{s='high';t='Luz alta';k='warn'}
  }
  sc.dataset.s=s;$('chip').textContent=t;$('chip').dataset.k=k;
  $('val').textContent=d.s?'--':(cal?v.toFixed(0):v.toFixed(1));
  $('uni').textContent=d.s?'':(cal?'µmol m⁻² s⁻¹':'cuentas');
  $('bn').textContent=b;$('bri').style.width=(b/255*100)+'%';
  const mx=Math.max(400,...d.h);
  [...sens.children].forEach((e,i)=>e.style.height=Math.max(3,Math.min(100,(d.s?0:d.h[i])/mx*100))+'%');
  $('hu').textContent=cal?'µmol m⁻² s⁻¹':'cuentas';
  $('gan').textContent='Ganancia '+d.g+'X';
  $('sat').textContent=d.x?'Saturado':'Sin saturación';
  const f=d.d0?new Date(d.d0*864e5).toLocaleDateString('es',{day:'numeric',month:'short',timeZone:'UTC'}):'';
  $('ses').textContent='Sesión '+d.n+(f?' · desde '+f:' · sin fecha aún')+(d.dd>=0?' · día '+d.dd:'');
}

/* Nueva sesion. Primero baja el CSV de la sesion actual y solo si se pudo pide confirmar. La ESP32 no borra nada */
async function nuevaSesion(){
  if(!D)return;
  const n=D.n;
  if(!confirm('Primero se descarga el registro de la sesión '+n+'. Después empieza la sesión '+(n+1)+'. No se borra nada.'))return;
  try{
    const r=await fetch('/datos.csv',{cache:'no-store'});
    if(!r.ok)throw 0;
    const u=URL.createObjectURL(await r.blob()),a=document.createElement('a');
    a.href=u;a.download='registro_luz_s'+String(n).padStart(3,'0')+'.csv';
    document.body.appendChild(a);a.click();a.remove();
    setTimeout(()=>URL.revokeObjectURL(u),10000);
  }catch(e){alert('No se pudo descargar el registro. La sesión no cambió.');return}
  if(!confirm('¿Se guardó el archivo? Aceptar empieza la sesión '+(n+1)+'.'))return;
  fetch('/api/sesion',POST).then(r=>{if(!r.ok)throw 0}).catch(()=>alert('No se pudo empezar la sesión nueva.'));
}

function draw(){
  const c=$('g'),x=c.getContext('2d'),w=c.clientWidth,h=c.clientHeight,k=devicePixelRatio||1,cal=D&&D.p!==null;
  if(c.width!==Math.round(w*k)){c.width=Math.round(w*k);c.height=Math.round(h*k)}
  x.setTransform(k,0,0,k,0,0);x.clearRect(0,0,w,h);
  if(H.length<2)return;
  const pl=40,pb=18,pw=w-pl,ph=h-pb;
  let lo=Math.min(...H),hi=Math.max(...H);
  if(cal){lo=Math.min(lo,S.ref*.8);hi=Math.max(hi,S.ref*1.2)}
  const p=((hi-lo)||1)*.12;lo-=p;hi+=p;
  const Y=v=>ph-(v-lo)/(hi-lo)*ph,Sx=Math.max(H.length-1,59),X=i=>pl+pw-(H.length-1-i)*pw/Sx,gr='#1f9d63';
  const dec=cal||hi>=1000?0:((hi-lo)<2?2:1);
  x.font='10px system-ui,sans-serif';x.fillStyle='#587063';x.strokeStyle='#e3ece4';x.lineWidth=1;
  x.textAlign='right';x.textBaseline='middle';
  [hi,(hi+lo)/2,lo].forEach(v=>{const y=Math.round(Y(v))+.5;x.beginPath();x.moveTo(pl,y);x.lineTo(w,y);x.stroke();x.fillText(v.toFixed(dec),pl-6,Math.min(ph-5,Math.max(5,y)))});
  x.textBaseline='alphabetic';x.textAlign='left';x.fillText('hace '+(Sx<120?Sx+' s':Math.round(Sx/60)+' min'),pl,h-4);
  x.textAlign='right';x.fillText('ahora',w,h-4);
  if(cal){
    x.fillStyle='#dcf3e5';x.fillRect(pl,Y(S.ref*1.1),pw,Y(S.ref*.9)-Y(S.ref*1.1));
    x.strokeStyle=gr;x.globalAlpha=.55;x.setLineDash([5,5]);x.lineWidth=1.2;x.beginPath();x.moveTo(pl,Y(S.ref));x.lineTo(w,Y(S.ref));x.stroke();x.setLineDash([]);x.globalAlpha=1;
    x.fillStyle=gr;x.textAlign='left';x.fillText('setpoint',pl+4,Y(S.ref)-4);
  }
  const g=x.createLinearGradient(0,0,0,ph);g.addColorStop(0,gr+'33');g.addColorStop(1,gr+'00');
  x.beginPath();H.forEach((v,i)=>i?x.lineTo(X(i),Y(v)):x.moveTo(X(i),Y(v)));
  x.lineTo(X(H.length-1),ph);x.lineTo(X(0),ph);x.closePath();x.fillStyle=g;x.fill();
  x.beginPath();H.forEach((v,i)=>i?x.lineTo(X(i),Y(v)):x.moveTo(X(i),Y(v)));
  x.strokeStyle=gr;x.lineWidth=2.4;x.lineJoin='round';x.stroke();
}

/* Lo que el usuario toco manda durante 2,5 s. Despues se vuelve a copiar el estado real de la ESP32 */
function sync(d){
  if(Date.now()-tAct<2500)return;
  S.ref=d.r;S.auto=!d.m;S.on=!!d.e;S.col=CK[d.k];S.scope=AL[d.a];S.idx=d.i;S.bri=d.u;
  uiDesdeS();
}
function enviar(){
  tAct=Date.now();clearTimeout(tm);
  tm=setTimeout(()=>{
    const q=S.auto?'m=0':'m=1&e='+(+S.on)+'&k='+CK.indexOf(S.col)+'&a='+AL.indexOf(S.scope)+'&i='+S.idx+'&b='+S.bri;
    fetch('/api/manual?'+q,POST).catch(()=>{});
  },250);
}
function cambio(){uiDesdeS();vista(D);enviar()}
function cambiarRef(d){
  S.ref=Math.max(MIN,Math.min(MAX,S.ref+d));tAct=Date.now();$('ref').textContent=S.ref;draw();
  clearTimeout(tr);tr=setTimeout(()=>fetch('/api/ref?v='+S.ref,POST).catch(()=>{}),400);
}

function conexion(b){
  $('net').className='pill '+(b?'on':'off');
  $('nt').textContent=b?'Conectado':'Sin conexión';
  $('scene').style.opacity=b?1:.6;
  if(!b){$('chip').textContent='Reconectando';hora=false}
  else if(!hora){hora=true;fetch('/api/hora?t='+Math.floor(Date.now()/1000),POST).catch(()=>{hora=false})}
}
async function tick(){
  try{
    const r=await fetch('/api/estado',{cache:'no-store'});
    if(!r.ok)throw 0;
    const d=await r.json();
    D=d;sync(d);vista(d);
    if(!d.s){H.push(d.p!==null?d.p:d.c);if(H.length>N)H.shift()}
    draw();conexion(true);
  }catch(e){conexion(false)}
  setTimeout(tick,1000);
}

$('mode').onclick=e=>{
  const b=e.target.closest('button');if(!b)return;
  S.auto=b.dataset.m==='auto';
  if(S.auto){S.on=true;S.col='mix';S.scope='all';S.idx=1}
  else{S.bri=D?D.b:S.bri}
  cambio();
};
$('fan').onclick=e=>{const b=e.target.closest('button');if(!b)return;pinta('fan','p',b.dataset.p,'aria-selected');document.querySelectorAll('.pane').forEach(p=>p.hidden=p.dataset.p!==b.dataset.p)};
$('cols').onclick=e=>{const b=e.target.closest('button');if(!b)return;S.col=b.dataset.c;cambio()};
$('scp').onclick=e=>{const b=e.target.closest('button');if(!b)return;S.scope=b.dataset.s;S.idx=1;cambio()};
$('im').onclick=()=>{S.idx=S.idx<=1?maxIdx():S.idx-1;cambio()};
$('ip').onclick=()=>{S.idx=S.idx>=maxIdx()?1:S.idx+1;cambio()};
$('rs').oninput=()=>{S.bri=+$('rs').value;rango();cambio()};
$('sw').onclick=()=>{S.on=!S.on;cambio()};
$('rm').onclick=()=>cambiarRef(-5);$('rp').onclick=()=>cambiarRef(5);
$('ns').onclick=nuevaSesion;
addEventListener('resize',draw);
uiDesdeS();tick();
</script></body></html>)rawliteral";
