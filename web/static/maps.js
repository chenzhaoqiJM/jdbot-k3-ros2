'use strict';

const mapLibrary = (() => {
  const dialog = $('library'), edit = $('editMap'), canvas = $('previewCanvas');
  const view = rotationTools('previewRotation', () => resize(1));
  let maps = [], selected, trash = false, zoom = 1, editing = '', saving = false;
  let listRequest, previewRequest;
  const stem = m => m.name.slice(0,-5);
  const source = m => m.key.startsWith('package/') ? '导航包' : '已保存';
  const formatSize = bytes => bytes < 1048576 ? (bytes/1024).toFixed(1)+' KB' :
    (bytes/1048576).toFixed(2)+' MB';

  function update() {
    if (state.nav?.busy) {
      edit.close();
      dialog.close();
      return;
    }
    const locked = !connected || !!state.nav?.map || !!state.stopping || !!state.saving;
    $('useMap').disabled = locked || state.mapping || loadingMaps;
    $('applyEdit').disabled = $('renameMap').disabled = $('restoreMap').disabled =
      $('trashMap').disabled = locked || saving;
    say('libraryHint', !connected ? '连接中断，等待重新连接' :
      locked ? '导航、停止或保存期间仅可查看和下载地图' :
      state.mapping ? '请先停止建图，再选择导航地图' :
      trash ? '恢复时可以更改名称，避免覆盖已有地图' : '');
  }

  function message(text, failed = false) {
    say('libraryMessage',text);
    $('libraryMessage').classList.toggle('failed',failed);
  }

  async function get(path, signal) {
    const response = await fetch(path,{signal});
    if (!response.ok) throw new Error((await response.json()).error || '读取地图失败');
    return response;
  }

  // Nav2 writes P5, one byte per pixel. Consume only the header delimiter:
  // whitespace and '#' are valid values for the very first pixel.
  function drawPGM(bytes) {
    let offset = 0;
    function token() {
      while (offset < bytes.length) {
        if (bytes[offset] === 35) {
          while (offset < bytes.length && bytes[offset] !== 10) ++offset;
        } else if (bytes[offset] <= 32) ++offset;
        else break;
      }
      const start = offset;
      while (bytes[offset] > 32 && bytes[offset] !== 35) ++offset;
      return new TextDecoder().decode(bytes.subarray(start,offset));
    }
    if (token() !== 'P5') throw new Error('暂时仅支持预览二进制 PGM 地图');
    const width = Number(token()), height = Number(token()), max = Number(token());
    if (bytes[offset] === 13 && bytes[offset+1] === 10) ++offset;
    ++offset;
    if (![width,height].every(n => Number.isInteger(n) && n > 0 && n <= 16384) ||
        max !== 255 || bytes.length - offset !== width * height) throw new Error('PGM 格式或尺寸无效');
    canvas.width = width;
    canvas.height = height;
    const ctx = canvas.getContext('2d'), rgba = ctx.createImageData(width,height);
    for (let i = offset, p = 0; i < bytes.length; ++i,p+=4) {
      const v = bytes[i];
      if (v === 205) continue;
      rgba.data[p] = rgba.data[p+1] = rgba.data[p+2] = v;
      rgba.data[p+3] = 255;
    }
    ctx.putImageData(rgba,0,0);
  }

  function resize(factor) {
    if (canvas.hidden || !dialog.open) return;
    zoom = factor ? Math.max(1,Math.min(8,zoom*factor)) : 1;
    const box = $('previewScroll');
    // 滚动范围按旋转后的外接矩形计算，放大后四角仍可查看。
    const [w,h] = rotatedSize(canvas.width,canvas.height,view.degrees*Math.PI/180);
    const scale = zoom*Math.min((box.clientWidth-24)/w,(box.clientHeight-24)/h);
    $('previewBounds').style.width = w*scale+'px';
    $('previewBounds').style.height = h*scale+'px';
    canvas.style.width = canvas.width*scale+'px';
    canvas.style.height = canvas.height*scale+'px';
    canvas.style.transform = 'translate(-50%,-50%) rotate('+view.degrees+'deg)';
    box.scrollLeft = (box.scrollWidth - box.clientWidth)/2;
    box.scrollTop = (box.scrollHeight - box.clientHeight)/2;
    $('zoomIn').disabled = zoom >= 8;
    $('zoomOut').disabled = zoom <= 1;
  }
  $('zoomIn').onclick = () => resize(1.5);
  $('zoomOut').onclick = () => resize(1/1.5);
  $('zoomFit').onclick = () => resize();
  new ResizeObserver(() => resize()).observe($('previewScroll'));

  async function select(map) {
    previewRequest?.abort();
    selected = map;
    $('noMaps').hidden = !!map;
    $('selectedMap').hidden = !map;
    if (!map) return;
    for (const button of $('mapList').children)
      button.setAttribute('aria-pressed',button.dataset.map === map.key);
    say('mapTitle',stem(map));
    say('mapSource',(trash ? '回收站' : source(map))+(map.editable ? '' : ' · 只读'));
    say('mapSize',formatSize(map.bytes));
    say('mapResolution',map.resolution+' m/格');
    say('mapOrigin',map.origin.slice(0,2).map(v => +v.toFixed(3)).join(', ')+' m');
    say('physicalSize','—');
    $('renameMap').hidden = $('trashMap').hidden = trash || !map.editable;
    $('restoreMap').hidden = !trash || !map.editable;
    $('useMap').hidden = trash;
    $('previewStatus').hidden = false;
    canvas.hidden = $('previewZoom').hidden = $('previewRotation').hidden = true;
    view.set(0);
    say('previewStatus','读取地图中…');
    update();
    const request = previewRequest = new AbortController();
    try {
      const response = await get('/maps/image/'+map.key,request.signal);
      const bytes = new Uint8Array(await response.arrayBuffer());
      if (request.signal.aborted) return;
      drawPGM(bytes);
      say('physicalSize',[canvas.width,canvas.height].map(n => +(n*map.resolution).toFixed(2)).join(' × ')+' m');
      $('previewStatus').hidden = true;
      canvas.hidden = $('previewZoom').hidden = $('previewRotation').hidden = false;
      resize();
    } catch (e) {
      if (!request.signal.aborted) say('previewStatus',e.message);
    }
  }

  function list(wanted) {
    const filter = $('mapFilter').value.trim().toLowerCase();
    const visible = maps.filter(m => m.name.toLowerCase().includes(filter));
    say('mapCount',visible.length+' 张');
    say('noMaps',filter ? '没有匹配的地图' : trash ? '回收站为空' : '暂无地图，请先建图并保存');
    $('mapList').replaceChildren(...visible.map(m => {
      const row = document.createElement('button'), title = document.createElement('span');
      const detail = document.createElement('small');
      row.title = title.textContent = stem(m);
      row.dataset.map = m.key;
      detail.textContent = (trash ? '' : source(m)+' · ')+
        new Date(m.modified*1000).toLocaleDateString('zh-CN');
      row.append(title,detail);
      row.onclick = () => { message(''); select(m); };
      return row;
    }));
    select(visible.find(m => m.key === wanted) || visible[0]);
  }

  async function load(recycled, wanted, notice = '') {
    trash = recycled;
    message(notice);
    listRequest?.abort();
    const request = listRequest = new AbortController();
    $('available').setAttribute('aria-pressed',!trash);
    $('trashed').setAttribute('aria-pressed',trash);
    $('mapFilter').value = '';
    maps = [];
    list();
    say('noMaps','正在读取地图列表…');
    try {
      const response = await get(trash ? '/maps/trash' : '/maps',request.signal);
      const results = await response.json();
      if (request.signal.aborted) return;
      maps = results.sort((a,b) => Number(a.key.startsWith('package/')) -
        Number(b.key.startsWith('package/')) || b.modified-a.modified);
      list(wanted);
    } catch (e) {
      if (!request.signal.aborted) say('noMaps','无法读取地图，请刷新重试');
    }
  }

  $('manage').onclick = () => {
    halt();
    clearPick();
    dialog.showModal();
    load(false,state.nav?.map || (navTab && $('maps').value));
  };
  $('closeLibrary').onclick = () => dialog.close();
  dialog.onkeydown = e => {
    if (e.key === 'Escape') { e.preventDefault(); dialog.close(); }
  };
  dialog.onclose = () => {
    listRequest?.abort();
    previewRequest?.abort();
    draw();
  };
  $('available').onclick = () => load(false);
  $('trashed').onclick = () => load(true);
  $('reloadLibrary').onclick = () => load(trash,selected?.key);
  $('mapFilter').oninput = () => list(selected?.key);
  $('useMap').onclick = async () => {
    const key = selected.key;
    if (!await refreshMaps(key)) return message('无法获取地图列表，请刷新重试',true);
    if (selected?.key !== key) return;
    if ($('maps').value !== key) return message('地图列表已变更，请刷新后重新选择',true);
    if ($('useMap').disabled || !dialog.open) return;
    navTab = true;
    dialog.close();
    updateNavigation(state.nav,connected && state.online);
    $('navTab').focus();
  };
  $('downloadMap').onclick = async () => {
    const map = selected;
    try {
      const reply = await get('/maps/zip/'+map.key,AbortSignal.timeout(15000));
      const link = document.createElement('a');
      link.download = stem(map)+'.zip';
      link.href = URL.createObjectURL(await reply.blob());
      link.click();
      setTimeout(() => URL.revokeObjectURL(link.href),30000);
    } catch (e) { message(e.message,true); }
  };

  function prompt(action,title) {
    editing = action;
    const removing = action === 'trash';
    say('editTitle',title);
    say('editPrompt',removing ? '将「'+stem(selected)+'」移入回收站？地图将从导航列表中移除，可随时恢复。' :
      action === 'rename' ? '新名称（1–48 个英文字母、数字、下划线或短横线）' : '恢复后的地图名称');
    $('newName').hidden = $('newName').disabled = removing;
    $('newName').value = stem(selected);
    say('editError','');
    say('applyEdit',removing ? '移入回收站' : '确认');
    $('applyEdit').classList.toggle('danger',removing);
    edit.showModal();
    if (!removing) $('newName').select();
  }
  $('renameMap').onclick = () => prompt('rename','重命名地图');
  $('trashMap').onclick = () => prompt('trash','移入回收站');
  $('restoreMap').onclick = () => prompt('restore','恢复地图');
  $('cancelEdit').onclick = () => edit.close();
  edit.oncancel = e => { if (saving) e.preventDefault(); };
  $('editForm').onsubmit = async e => {
    e.preventDefault();
    if ($('applyEdit').disabled) return;
    saving = $('cancelEdit').disabled = true;
    update();
    const key = selected.key;
    try {
      const result = await post('/maps/'+editing,{key,name:$('newName').value.trim()});
      const changed = await result.json();
      edit.close();
      const notice = {rename:'已重命名',trash:'已移入回收站',restore:'已恢复地图'};
      load(false,changed.key,notice[editing]);
      refreshMaps($('maps').value === key ? changed.key : '');
    } catch (e) { say('editError',e.message); }
    finally { saving = $('cancelEdit').disabled = false; update(); }
  };
  return {update};
})();
