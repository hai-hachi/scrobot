"""Read-only standalone frontend previews; never launch a lab backend."""
from pathlib import Path
import re
from tools.labs.shared.browser_assets import browser_asset
from tools.labs.shared.web_assets import read_web_asset

ROOT = Path(__file__).resolve().parents[2]
PAGES = {name: ROOT / (name + '_lab') / 'web' / ('dashboard.html' if name == 'odometry' else 'index.html')
         for name in ('lighting', 'mesh', 'mobility', 'odometry', 'camera', 'yolo')}
PAGES['performance'] = ROOT / 'performance_lab/web/index.html'
for section in ('planning', 'tracking', 'integration'):
    PAGES['nav2-' + section] = ROOT / 'nav2_lab' / section / 'web/index.html'

def preview(key):
    path = PAGES[key]
    html = read_web_asset(path).decode('utf-8')
    def asset(route):
        shared = browser_asset(route, nav2=True)
        if shared:
            return shared[0]
        if key.startswith('nav2-'):
            for prefix, section in (('/tracker/', 'tracking'), ('/integration/', 'integration')):
                if route.startswith(prefix):
                    return ROOT / 'nav2_lab' / section / 'web' / route[len(prefix):]
            if route == '/lab-rtf.js':
                return ROOT / 'nav2_lab/shared/rtf_control.js'
            return ROOT / 'nav2_lab/planning/web' / route.lstrip('/')
        return path.parent / route.lstrip('/')
    def inline_script(match):
        source = asset(match[1])
        return '<script>' + source.read_text(encoding='utf-8').replace('</script', '<\\/script') + '</script>'
    # Keep deferred scripts deferred by placing them at the end of the document.
    scripts = []
    def collect(match):
        scripts.append(inline_script(match))
        return ''
    html = re.sub(r'<script[^>]*src="(/[^"]+)"[^>]*></script>', collect, html)
    html = re.sub(r'<link[^>]*href="(/[^"]+\.css)"[^>]*>', lambda m: '<style>' + asset(m[1]).read_text(encoding='utf-8') + '</style>', html)
    guard = """<meta http-equiv="Content-Security-Policy" content="default-src 'none'; script-src 'unsafe-inline' 'unsafe-eval'; style-src 'unsafe-inline'; img-src data: blob:; font-src data:; connect-src 'none'; form-action 'none'; base-uri 'none'">
<script>
window.fetch=(url,options={})=>String(url)==='/api/sim-speed' && (!options.method || options.method==='GET')
 ? Promise.resolve({ok:true,json:async()=>({max_rtf:1,running:false})})
 : new Promise(()=>{});
window.setInterval=()=>0;
document.addEventListener('scrobot:components-ready',()=>{
 const badge=document.querySelector('.sc-connection-badge');
 if(badge){badge.textContent='Visual preview · offline';badge.dataset.state='pending';}
});
</script>"""
    html = re.sub(r'<head[^>]*>', lambda m:m[0]+guard, html, count=1)
    if key.startswith('nav2-'):
        for route, section in (('/', 'planning'), ('/tracker', 'tracking'), ('/integration', 'integration')):
            html = html.replace('href="'+route+'"', 'href="/visual/nav2-'+section+'"')
    marker = '<!-- SCROBOT_LAB_LAYOUT_BEGIN -->' if key == 'performance' else '</body>'
    return html.replace(marker, ''.join(scripts) + marker, 1)
