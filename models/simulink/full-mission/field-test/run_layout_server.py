"""Start a localhost-only editor that computes a new native Simulink mission on demand."""
import argparse
import gzip
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import os
from pathlib import Path
import secrets
import shutil
import subprocess
import sys
from threading import Lock, Thread
from urllib.parse import urlsplit

from makeSensorCases import comparisons

STUDY=Path(__file__).resolve().parent
MEDIA_TYPES={".html":"text/html; charset=utf-8",".js":"text/javascript; charset=utf-8",
             ".webp":"image/webp",".gif":"image/gif"}


def options(seed, direction):
    first="right" if direction=="COUNTER" else "left"
    far="left" if first=="right" else "right"
    result=[]
    for section in (first,"top",far):
        for row in (40,60):
            for gate in (0,50,100):
                across=(gate-50)*.01
                wall=1.5-row*.01
                x,y={"right":(wall,across),"top":(across,wall),"left":(-wall,across)}[section]
                result.append(dict(id=f"{section}_{row}_{gate}",x=x,y=y,
                                   required=section==first and row==60 and gate==50))
    return result


def build_case(request):
    if not isinstance(request,dict) or set(request)!={"direction","seed","pillars","depth","outage"}:
        raise ValueError("Expected layout, direction, seed and sensor options.")
    direction, seed=request["direction"],request["seed"]
    if direction not in ("CLOCK","COUNTER") or type(seed) is not int or not 0<=seed<2**31:
        raise ValueError("Choose a direction and an integer seed from 0 to 2147483647.")
    if type(request["depth"]) is not bool or type(request["outage"]) is not bool:
        raise ValueError("Invalid sensor options.")
    choices={s["id"]:s for s in options(seed,direction)}
    mandatory=next(s["id"] for s in choices.values() if s["required"])
    pillars=request["pillars"]
    if not isinstance(pillars,dict) or not 1<=len(pillars)<=5 or mandatory not in pillars:
        raise ValueError("Keep the first-straight witness pillar and select up to five pillars.")
    if any(key not in choices or value not in ("RED","GREEN") for key,value in pillars.items()):
        raise ValueError("Use the marked slots and the two competition colours.")
    for side in ("left","right","top"):
        section=[key.split("_")[-1] for key in pillars if key.startswith(side+"_")]
        if len(section)>2 or (len(section)==2 and set(section)!={"0","100"}):
            raise ValueError("A straight may carry one pillar or a pair one metre apart.")
    base=next(comparisons())
    base.update(id="custom-layout",seed=seed,direction=direction,slot=mandatory,color=pillars[mandatory],
        pillars=[dict(id=key,color=value) for key,value in sorted(pillars.items())], stopAtContact=True,
        depthCamera=request["depth"],useDepthReserve=request["depth"],
        requireColourEvidence=True,blindWindow=[4,14] if request["outage"] else [0,0])
    return base


def matlab_string(text):
    return "'"+str(text).replace("'","''")+"'"


class LocalLab(ThreadingHTTPServer):
    allow_reuse_address=False

    def __init__(self, port, destination, matlab):
        super().__init__(("127.0.0.1",port),Handler)
        self.destination=destination.resolve()
        self.destination.mkdir(parents=True,exist_ok=True)
        self.matlab=matlab
        self.token=secrets.token_urlsafe(24)
        self.lock=Lock()
        self.jobs={}
        for existing in self.destination.iterdir():
            if len(existing.name)!=16 or any(c not in "0123456789abcdef" for c in existing.name):
                continue
            report=existing/"view/sensor-scores.json"
            if report.is_file() and (existing/"view/index.html").is_file():
                try:
                    score=json.loads(report.read_bytes())[0]
                    self.jobs[existing.name]=self.ready_result(existing.name, score)
                except (ValueError,IndexError,KeyError):
                    continue
        self.active=False
        self.origin=f"http://127.0.0.1:{self.server_port}"

    def submit(self, scenario):
        with self.lock:
            if self.active:raise ValueError("A mission is already running. Wait for its result.")
            job=secrets.token_hex(8)
            self.jobs[job]={"status":"running"}
            self.active=True
        Thread(target=self.run_mission,args=(job,scenario),daemon=True).start()
        return job

    def run_mission(self, job, scenario):
        root=self.destination/job
        result={"status":"error","message":"The mission stopped. See the local run log."}
        try:
            root.mkdir()
            settings=root/"scenario.json"
            settings.write_text(json.dumps([scenario],indent=2)+"\n",encoding="utf-8")
            native=root/"native"
            python=matlab_string(sys.executable)
            params=matlab_string(STUDY/"results/parameters.csv")
            code=(f"addpath({matlab_string(STUDY.parent)}); p=readmatrix({params});"
                  f"runMissionLab({python},{matlab_string(native)},{matlab_string(settings)},p,true);")
            with (root/"run.log").open("wb") as log:
                subprocess.run([self.matlab,"-wait","-noFigureWindows","-batch",code],cwd=STUDY.parent,
                               stdout=log,stderr=subprocess.STDOUT,check=True,timeout=360)
            view=root/"view"
            subprocess.run([sys.executable, str(STUDY/"exportSensorReplay.py"),str(view),str(native)],
                           cwd=STUDY,check=True,timeout=120)
            for name in ("mission-viewer.js","field-corner.gif"):
                shutil.copy2(STUDY/name,view/name)
            shutil.copy2(STUDY/"mission-replay.html",view/"index.html")
            score=json.loads((view/"sensor-scores.json").read_bytes())[0]
            result=self.ready_result(job, score)
        except (OSError, subprocess.SubprocessError, ValueError):
            pass
        finally:
            with self.lock:
                self.jobs[job]=result
                self.active=False

    @staticmethod
    def ready_result(job, score):
        return {"status":"ready","replay":f"/runs/{job}/index.html","score":score}


class Handler(BaseHTTPRequestHandler):
    protocol_version="HTTP/1.1"

    def allowed(self):
        return self.headers.get("Host")==urlsplit(self.server.origin).netloc

    def send_data(self,status,mime,data):
        zipped=(mime.startswith(("text/","application/json")) and len(data)>4096 and
                "gzip" in self.headers.get("Accept-Encoding",""))
        if zipped:
            data=gzip.compress(data,compresslevel=3)
        self.send_response(status)
        self.send_header("Content-Type",mime)
        self.send_header("Content-Length",str(len(data)))
        self.send_header("Cache-Control","no-store")
        self.send_header("X-Content-Type-Options","nosniff")
        if zipped:
            self.send_header("Content-Encoding","gzip")
            self.send_header("Vary","Accept-Encoding")
        self.end_headers()
        view=memoryview(data)
        for offset in range(0,len(view),16384):
            self.wfile.write(view[offset:offset+16384])
        self.wfile.flush()

    def reply(self,value,status=200):
        self.send_data(status,"application/json",json.dumps(value).encode())

    def do_GET(self):
        if not self.allowed():return self.send_error(403)
        path=urlsplit(self.path).path
        if path=="/api/config":
            return self.reply({"token":self.server.token,
                               "layouts":{d:options(0,d) for d in ("COUNTER","CLOCK")}})
        if path.startswith("/api/jobs/"):
            with self.server.lock:
                result=self.server.jobs.get(path.removeprefix("/api/jobs/"))
            return self.reply(result or {"status":"unknown"},200 if result else 404)
        if path=="/":
            file=STUDY/"layout-editor.html"
        elif path.startswith("/runs/"):
            _,_,key,*parts=path.split("/")
            with self.server.lock:
                job=self.server.jobs.get(key)
            if not job or job["status"]!="ready" or not parts:return self.send_error(404)
            base=self.server.destination/key/"view"
            file=base.joinpath(*parts).resolve()
            if not file.is_relative_to(base) or file.suffix not in MEDIA_TYPES:
                return self.send_error(404)
        else:
            return self.send_error(404)
        if not file.is_file():return self.send_error(404)
        return self.send_data(200,MEDIA_TYPES[file.suffix],file.read_bytes())

    def do_POST(self):
        if (not self.allowed() or self.path!="/api/jobs" or
                self.headers.get("Origin")!=self.server.origin or
                self.headers.get("X-Mission-Token")!=self.server.token):
            return self.send_error(403)
        try:
            length=int(self.headers.get("Content-Length","0"))
            if not 1<=length<=4096:raise ValueError("Invalid layout size.")
            job=self.server.submit(build_case(json.loads(self.rfile.read(length))))
        except (ValueError, TypeError) as error:
            return self.reply({"message":str(error)},400)
        return self.reply({"id":job},202)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--matlab",required=True,type=Path)
    parser.add_argument("--output",required=True,type=Path)
    parser.add_argument("--port",type=int,default=8792)
    args=parser.parse_args()
    if not args.matlab.is_file():parser.error("Specify the local MATLAB executable.")
    os.environ["PYTHONDONTWRITEBYTECODE"]="1"
    with LocalLab(args.port,args.output,str(args.matlab.resolve())) as lab:
        print(lab.origin,flush=True)
        lab.serve_forever()

if __name__=="__main__":
    main()
