"""Offline Hub rendering smoke test; intercept APIs, never starts ROS or Gazebo."""
from pathlib import Path
from playwright.sync_api import sync_playwright

ROOT = Path(__file__).resolve().parents[1]
html = (ROOT/'web/index.html').read_text()
html = html.replace('<link rel="stylesheet" href="/style.css">','').replace('<script src="/app.js" defer></script>','')
css = (ROOT/'web/style.css').read_text()
js = (ROOT/'web/app.js').read_text()

MOCK = """() => {
  const labs = [
    ['lighting','Lighting','World',8765], ['mesh','Mesh','World',8771],
    ['performance','Performance','World',8774], ['mobility','Mobility','Robot',8766],
    ['odometry','Odometry','Robot',8767], ['camera','Camera & AprilTags','Perception',8769],
    ['yolo','YOLO','Perception',8770], ['nav2','Nav2','Navigation',8772]
  ].map(([key,label,group,port])=>({key,label,group,port,summary:label+' experiment calibration and analysis',configs:[key],pages:[{title:'Overview',path:'/'}]}));
  window.localStorage = {getItem:()=>null,setItem:()=>{}};
  const data = {
    '/api/catalog':{labs,groups:['World','Robot','Perception','Navigation'],recipes:[{group:'World',name:'Lighting calibration',lab:'lighting',path:'/',description:'World scene'},{group:'Navigation',name:'Tracking validation',lab:'nav2',path:'/',description:'Controller comparison'}]},
    '/api/status':{lab:null,state:'stopped',ready:false,speed:Object.fromEntries(labs.map(x=>[x.key,.25])),workspace:{ros_sourced:false,ros_domain_id:'default'}},
    '/api/configs':{files:labs.map(x=>({key:x.key,valid:true,saved:true,path:'tools/labs/configs/labs/'+x.key+'_lab.yaml',sha256:'abcdef0123456'})), production:[{key:'camera',source_sha256:'12345678901234',installed_exists:false,matches_installed:null}]} ,
    '/api/profiles':{profiles:[]}, '/api/runs?limit=100':{runs:[]}, '/api/logs':{text:''}
  };
  window.fetch = async url => ({ok:true,json:async()=>data[url]||{runs:[]},status:200});
}"""

with sync_playwright() as p:
  browser = p.chromium.launch(headless=True, executable_path='/usr/bin/chromium', args=['--no-sandbox'])
  for width in (1440,1024,768,390):
    page = browser.new_page(viewport={'width':width,'height':900}, device_scale_factor=1)
    errors = []
    page.on('pageerror',lambda x:errors.append(str(x)))
    page.set_content(html, wait_until='domcontentloaded')
    page.evaluate(MOCK)
    page.add_style_tag(content=css)
    page.add_script_tag(content=js)
    page.get_by_role('heading',name='Overview').wait_for()
    page.get_by_text('Workspaces',exact=True).first.wait_for()
    page.screenshot(path=f'/mnt/data/scrobot_hub_overview_{width}.png', full_page=True)
    page.get_by_role('button',name='Nav2',exact=True).first.click()
    page.get_by_role('heading',name='Nav2').first.wait_for(timeout=2000)
    page.screenshot(path=f'/mnt/data/scrobot_hub_nav2_{width}.png', full_page=True)
    page.get_by_role('button',name='Profiles & YAML').click()
    page.get_by_role('heading',name='Saved lab configurations').wait_for()
    page.get_by_role('button',name='Saved runs').click()
    page.get_by_role('heading',name='Results index').wait_for()
    size=page.evaluate('''() => ({scroll:document.documentElement.scrollWidth,viewport:innerWidth,footer:document.querySelector('.actionbar').getBoundingClientRect().bottom})''')
    print(width,size,'errors',errors)
    assert size['scroll'] <= width+1, 'Horizontal page overflow'
    assert not errors, errors
    page.close()
  browser.close()
