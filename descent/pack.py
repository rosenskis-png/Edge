"""Package a no-install, offline build after compiling the wasm32 library."""
from pathlib import Path
import base64
here = Path(__file__).resolve().parent
wasm = here.parent / 'target/wasm32-unknown-unknown/release/edge_descent.wasm'
page = (here/'web/index.html').read_text(encoding='utf8')
(here.parent/'target/First-Descent.html').write_text(
    page.replace('__WASM__',base64.b64encode(wasm.read_bytes()).decode()),encoding='utf8')
