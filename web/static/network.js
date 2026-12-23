'use strict';
(() => {
  const dialog = $('networkDialog');
  const messages = {
    checking:'正在验证管理码…', braking:'正在停车，等待底盘确认静止…',
    changing:'已确认停车，正在切换网络。请按上方提示重新连接。',
    auth:'管理码有误或请求已过期，请重试。', invalid:'请检查 Wi-Fi 名称和密码格式。',
    unknown:'未找到已保存的网络，请输入密码。', slow:'操作过快，请稍后再试。',
    unsafe:'未确认停车，已取消切换。请检查底盘反馈。',
    ok:'网络已连接。', restored:'连接失败，已恢复原网络。请检查名称和密码。',
    fallback:'连接失败，已启用展示热点。', timeout:'操作超时，请重新检查当前网络。',
    failed:'切换失败，请检查小车网络。', offline:'网络管理服务不可用。'
  };
  let ap = false, pending = false, info, timer, error = '', generation = 0;

  function render() {
    const n = info || {};
    const block = !n.publicKey ? '等待网络管理服务…' :
      !connected ? '网页连接中断，请确认当前网络。' :
      !state.online ? '底盘离线，无法确认停车。' :
      state.mapping || state.saving || state.stopping || state.nav?.map ?
        '请先停止建图或导航，等待保存完成。' :
      ap && n.mode === 'hotspot' ? '已在展示热点模式。' : '';
    say('netMode',({wifi:'Wi-Fi',hotspot:'展示热点',offline:'未连接'})[n.mode] || '读取中');
    $('netMode').classList.toggle('live',!!n.ip);
    say('netName',n.ssid || '');
    say('netIP',n.ip || '');
    const locked = pending || !!n.switching || !!state.switching;
    $('netApply').disabled = locked || !!block;
    for (const id of ['netWifi','netAP','netSSID','netPassword','netAdmin']) $(id).disabled = locked;
    say('netStatus',error || (locked ? messages[n.result] || '正在提交…' :
      block || messages[n.result] || '切换前将强制停车，当前网页可能断开。'));
  }

  function select(hotspot) {
    ap = hotspot;
    error = '';
    $('netWifi').setAttribute('aria-pressed',!ap);
    $('netAP').setAttribute('aria-pressed',ap);
    $('netFields').hidden = ap;
    $('netSSID').required = !ap;
    if (ap) $('netPassword').value = '';
    say('netApply',ap ? '停车并开启热点' : '停车并连接 Wi-Fi');
    const n = info || {};
    const guide = $('netGuide');
    guide.replaceChildren();
    if (n.publicKey) {
      const link = document.createElement('a');
      link.href = 'http://' + (ap ? n.address : n.hostname) + ':' + (location.port || 80) + '/';
      link.textContent = ap ? link.href : '重新打开小车控制台';
      guide.append(ap ? '请用独立热点密码连接 '+n.hotspot+'，然后打开\n' :
        '支持 WPA2 个人网络。连接失败会尝试恢复原网络。成功后请接入同一 Wi-Fi，再点击\n',link);
    }
    render();
  }

  async function refresh() {
    const token = ++generation;
    clearTimeout(timer);
    try {
      const res = await fetch('/network',{signal:AbortSignal.timeout(1600)});
      const data = await res.json();
      if (token !== generation || !dialog.open) return;
      const first = !info?.publicKey;
      info = data;
      if (first) select(ap);
      if (error.startsWith('连接中断')) error = '';
    } catch {
      if (token !== generation) return;
      error = '连接中断，请按上方提示重新连接。若失败，请恢复到原网络或连接展示热点。';
    }
    render();
    if (dialog.open) timer = setTimeout(refresh,info?.switching ? 300 : 1600);
  }

  $('network').onclick = () => {
    halt();
    info = null;
    select(false);
    dialog.showModal();
    refresh();
  };
  $('netClose').onclick = () => dialog.close();
  dialog.onclose = () => {
    ++generation;
    clearTimeout(timer);
    $('netForm').reset();
  };
  $('netWifi').onclick = () => select(false);
  $('netAP').onclick = () => select(true);
  $('netForm').onsubmit = async e => {
    e.preventDefault();
    if ($('netApply').disabled) return;
    const ssid = ap ? '' : $('netSSID').value;
    const password = ap ? '' : $('netPassword').value;
    const encoder = new TextEncoder();
    const size = s => encoder.encode(s).length;
    if (!ap && (!ssid.trim() || size(ssid)>32 || ssid===info.hotspot ||
        (password && (size(password)<8 || size(password)>63)))) {
      error = '请输入有效的 Wi-Fi 名称（最多 32 字节），密码为 8 至 63 字节。';
      return render();
    }
    if (!confirm('确认停车并切换到「'+(ap ? info.hotspot : ssid)+'」？当前连接将中断。')) return;
    pending = true;
    error = '';
    render();
    try {
      const payload = encoder.encode(JSON.stringify({challenge:info.challenge,admin:$('netAdmin').value,
        action:ap ? 'hotspot' : 'join',ssid,password}));
      const key = nacl.box.keyPair();
      const nonce = nacl.randomBytes(nacl.box.nonceLength);
      const server = Uint8Array.from(atob(info.publicKey), c => c.charCodeAt(0));
      const encrypted = nacl.box(payload,nonce,server,key.secretKey);
      const packet = btoa(String.fromCharCode(...key.publicKey,...nonce,...encrypted));
      await post('/network',{packet,stamp:state.stamp});
    } catch (e) {
      error = e.message || '请求失败，请检查连接。';
    } finally {
      pending = false;
      $('netAdmin').value = $('netPassword').value = '';
      if (dialog.open) refresh();
    }
  };
})();
