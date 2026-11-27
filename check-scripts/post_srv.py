import http.server,sys,os,functools
D=sys.argv[1]
class H(http.server.SimpleHTTPRequestHandler):
    def end_headers(self):
        self.send_header('Access-Control-Allow-Origin','https://cad.onshape.com')
        self.send_header('Access-Control-Allow-Private-Network','true')
        super().end_headers()
    def do_OPTIONS(self):
        self.send_response(204); self.send_header('Access-Control-Allow-Headers','*'); self.send_header('Access-Control-Allow-Methods','GET,POST'); self.end_headers()
    def do_POST(self):
        n=int(self.headers['Content-Length']); b=self.rfile.read(n)
        name=os.path.basename(self.path.strip('/')) or 'upload.bin'
        open(os.path.join(D,name),'wb').write(b)
        self.send_response(200); self.end_headers(); self.wfile.write(b'ok')
http.server.ThreadingHTTPServer(('127.0.0.1',8766),functools.partial(H,directory=D)).serve_forever()
