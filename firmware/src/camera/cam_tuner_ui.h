// Interface web do ajuste ao vivo, servida pela própria placa em http://192.168.4.1/.
// Sem dependências externas: a rede "torrador-cam" não tem internet.
#pragma once
#include <Arduino.h>

static const char kTunerHtml[] PROGMEM = R"rawliteral(<!doctype html>
<html lang="pt-br"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Câmera do torrador</title>
<style>
:root{--paper:#eef1f4;--card:#fff;--ink:#1c2430;--mut:#5d6877;--line:#d5dbe3;--acc:#1f5fbf;--bad:#b3261e;--warn:#9a6700}
*{box-sizing:border-box}
body{display:flex;margin:0 auto;width:100%;height:100vh;;max-width:1440px;padding:10px;background:var(--paper);color:var(--ink);font:15px/1.4 system-ui,-apple-system,"Segoe UI",sans-serif}
section{background:var(--card);border:1px solid var(--line);border-radius:8px;padding:12px;margin:0 0 10px}
h2{font-size:15px;margin:0 0 8px}
#wrap{position:relative;overflow:hidden;border-radius:6px;line-height:0;touch-action:none;cursor:crosshair;background:#000}
#cam{display:block;width:100%;min-height:150px;user-select:none;-webkit-user-select:none;-webkit-user-drag:none}
#roi{position:absolute;border:2px solid #00e5ff;box-shadow:0 0 0 999px rgba(0,0,0,.45);pointer-events:none}
.hint{color:var(--mut);font-size:13px;margin:6px 0 0}
#meas{display:flex;gap:12px}
#sw{width:64px;border-radius:6px;border:1px solid var(--line);flex:none}
#vals{display:grid;grid-template-columns:repeat(3,1fr);gap:4px 12px;flex:1;font-variant-numeric:tabular-nums}
#vals b{display:block;font-size:12px;color:var(--mut);font-weight:500}
#hist{display:block;width:100%;height:56px;margin-top:10px}
#flags{margin-top:6px;font-size:13px}
#flags span{margin-right:14px}
.row{display:grid;grid-template-columns:140px 1fr 64px;gap:8px;align-items:center;min-height:34px}
.row input[type=range]{width:100%;accent-color:var(--acc)}
.row input[type=checkbox]{width:20px;height:20px;justify-self:start;accent-color:var(--acc)}
.row output{text-align:right;font-variant-numeric:tabular-nums;color:var(--mut)}
.bar{display:flex;gap:8px;flex-wrap:wrap}
button,a.btn{font:inherit;padding:8px 12px;border-radius:6px;border:1px solid var(--line);background:#fff;color:var(--ink);text-decoration:none;cursor:pointer}
button.main{background:var(--acc);border-color:var(--acc);color:#fff}
code{display:block;margin-top:8px;padding:8px;background:#f4f6f8;border:1px solid var(--line);border-radius:6px;overflow-x:auto;white-space:nowrap;font-size:13px}
</style></head><body>

<section id="liveview" style="width:50%; height:100%;">
  <div id="wrap"><img id="cam" alt="Imagem ao vivo da câmera"><div id="roi"></div></div>
  <p class="hint">Arraste sobre a imagem para redefinir a região de medição. A área escura fica fora da medição.</p>
</section>

<section id="config" style="width:50%; height:100%; overflow-y:scroll;">
<section>
  <h2>Medição enviada ao controlador</h2>
  <div id="meas"><div id="sw"></div><div id="vals"></div></div>
  <canvas id="hist" width="320" height="56"></canvas>
  <div id="flags"></div>
  <p class="hint">Histograma de luminância da região. Barras vermelhas nas pontas indicam pixels estourados ou pretos.</p>
</section>

<div id="ctl"></div>

<section>
  <h2>Gravar</h2>
  <div class="bar">
    <button id="lock">Auto por 3 s e travar</button>
    <button id="save" class="main">Salvar na memória</button>
    <a class="btn" href="/snap" download>Baixar foto</a>
  </div>
  <code id="cmd"></code>
  <p class="hint" id="msg">Comando acima: cola no controlador para repetir a exposição manual.</p>
</section>
</section>

<script>
const $=s=>document.querySelector(s);
const WB=['auto','sol','nublado','escritório','lâmpada'];
const G=[
 ['Exposição e ganho',[['aec','Exposição automática'],['aec_value','Exposição',0,1200],['aec2','AEC2 (DSP)'],['ae_level','Nível da AE',-2,2],['agc','Ganho automático'],['agc_gain','Ganho',0,30],['gainceiling','Teto do ganho',0,6]]],
 ['Cor',[['awb','Balanço de branco auto'],['awb_gain','Ganho do AWB'],['wb_mode','Modo do balanço',0,4],['brightness','Brilho',-2,2],['contrast','Contraste',-2,2],['saturation','Saturação',-2,2]]],
 ['Sensor',[['lenc','Correção de lente'],['bpc','Pixels pretos ruins'],['wpc','Pixels brancos ruins'],['raw_gma','Gama do sensor']]],
 ['Iluminação',[['led','LED (%)',0,100]]]
];

let st={},timers={},drag=null;
const inp={},out={};

G.forEach(([title,items])=>{
  const s=document.createElement('section');
  s.innerHTML='<h2>'+title+'</h2>';
  items.forEach(([k,label,lo,hi])=>{
    const tog=lo===undefined,r=document.createElement('div');
    r.className='row';
    r.innerHTML='<label for="'+k+'">'+label+'</label><input id="'+k+'" '+
      (tog?'type="checkbox"':'type="range" min="'+lo+'" max="'+hi+'"')+'><output></output>';
    s.appendChild(r);
    inp[k]=r.querySelector('input');out[k]=r.querySelector('output');
    inp[k].addEventListener('input',()=>set(k,tog?+inp[k].checked:+inp[k].value));
  });
  $('#ctl').appendChild(s);
});

function put(k,v){fetch('/set?k='+k+'&v='+v).catch(()=>{});}

function set(k,v){
  st[k]=v;show(k);
  // Exposição e ganho manuais só valem com o automático desligado.
  if(k==='aec_value'&&st.aec){st.aec=0;show('aec');put('aec',0);}
  if(k==='agc_gain'&&st.agc){st.agc=0;show('agc');put('agc',0);}
  clearTimeout(timers[k]);
  timers[k]=setTimeout(()=>put(k,v),60);
}

function show(k){
  const i=inp[k],v=st[k];
  if(v===undefined)return;
  if(i.type==='checkbox'){i.checked=!!v;return;}
  i.value=v;
  out[k].textContent=k==='wb_mode'?WB[v]:v;
}

function showRoi(r){
  const e=$('#roi').style;
  e.left=r[0]*100+'%';e.top=r[1]*100+'%';e.width=r[2]*100+'%';e.height=r[3]*100+'%';
}

function paint(){
  for(const k in inp)
    if(!(inp[k].type==='range'&&document.activeElement===inp[k]))show(k);
  if(!drag)showRoi(st.roi);
  $('#sw').style.background='rgb('+st.rgb.join(',')+')';
  $('#vals').innerHTML=[['H',st.h],['S',st.s],['V',st.v],['L*',st.L],['a*',st.a],['b*',st.b]]
    .map(([n,v])=>'<div><b>'+n+'</b>'+v.toFixed(2)+'</div>').join('');

  const c=$('#hist'),g=c.getContext('2d'),h=st.hist,m=Math.max(...h,1),w=c.width/h.length;
  g.clearRect(0,0,c.width,c.height);
  h.forEach((n,i)=>{
    g.fillStyle=(i===0||i===h.length-1)?'#b3261e':'#1f5fbf';
    const bh=n/m*c.height;
    g.fillRect(i*w+1,c.height-bh,w-2,bh);
  });

  const f=[];
  if(st.hi>2)f.push('<span style="color:var(--bad)">estourado '+st.hi.toFixed(1)+'%</span>');
  if(st.lo>2)f.push('<span style="color:var(--warn)">preto '+st.lo.toFixed(1)+'%</span>');
  f.push('<span>válido '+(st.valid*100).toFixed(0)+'%</span>');
  $('#flags').innerHTML=f.join('');
  $('#cmd').textContent='CAM:EXP;'+st.aec_value+';'+st.agc_gain;
}

async function poll(){
  try{st=await(await fetch('/status',{cache:'no-store'})).json();paint();}catch(e){}
  setTimeout(poll,500);
}

// Fluxo de vídeo na porta 81 (servidor separado para não travar os comandos).
const cam=$('#cam'),src='http://'+location.hostname+':81/stream';
cam.src=src;
cam.onerror=()=>setTimeout(()=>{cam.src=src+'?'+Date.now();},2000);

// ROI: arrastar sobre a imagem.
const wrap=$('#wrap');
const frac=e=>{
  const b=cam.getBoundingClientRect();
  return[Math.min(1,Math.max(0,(e.clientX-b.left)/b.width)),Math.min(1,Math.max(0,(e.clientY-b.top)/b.height))];
};
const rect=(a,b)=>[Math.min(a[0],b[0]),Math.min(a[1],b[1]),Math.abs(a[0]-b[0]),Math.abs(a[1]-b[1])];
wrap.onpointerdown=e=>{drag={a:frac(e)};drag.r=rect(drag.a,drag.a);wrap.setPointerCapture(e.pointerId);};
wrap.onpointermove=e=>{if(!drag)return;drag.r=rect(drag.a,frac(e));showRoi(drag.r);};
wrap.onpointerup=()=>{
  if(!drag)return;
  const r=drag.r;drag=null;
  if(r[2]>0.03&&r[3]>0.03){
    st.roi=r;
    fetch('/roi?x='+r[0].toFixed(3)+'&y='+r[1].toFixed(3)+'&w='+r[2].toFixed(3)+'&h='+r[3].toFixed(3));
  }else showRoi(st.roi);
};

async function cmd(c,ok){
  $('#msg').textContent='Aguarde…';
  try{await fetch('/cmd?c='+c);$('#msg').textContent=ok;}
  catch(e){$('#msg').textContent='Sem resposta da câmera.';}
}
$('#lock').onclick=()=>cmd('lock','Exposição, ganho e balanço de branco travados. Ajuste os valores manualmente e salve.');
$('#save').onclick=()=>cmd('save','Configuração salva. Será aplicada na próxima inicialização.');

poll();
</script></body></html>
)rawliteral";
