// A request whose answer can be lost on the Bluetooth link.
export class Retry{
 constructor({send,wait=3000,limit=4}){this.send=send;this.wait=wait;this.limit=limit;this.stop();}
 stop(){this.key=null;this.progress=null;this.since=0;this.tries=0;}
 // key identifies what is awaited (null: nothing); progress changes as parts arrive.
 tick(key,progress,now){
  if(key===null){this.stop();return false;}
  if(key!==this.key){this.stop();this.key=key;this.progress=progress;this.since=now;return false;}
  if(progress!==this.progress){this.progress=progress;this.since=now;return false;}
  if(now-this.since<this.wait)return false;
  if(this.tries>=this.limit)return true;
  ++this.tries;this.since=now;this.send();return false;
 }
}
