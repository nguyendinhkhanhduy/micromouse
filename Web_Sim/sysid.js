export class IdentificationPanel{
 constructor({after,start,startSpeed}){
  this.id=null;this.rows=new Set();
  const s=document.createElement('section');s.className='panel pid-panel';
  s.innerHTML='<h2>Thu dữ liệu cho MATLAB</h2><p>Đặt xe trên sàn trống với tải sử dụng. Chọn điều khiển tay và bật điều khiển rồi bấm thu. Firmware mới cấp PWM liên tục từ đầu đến đủ 200 mẫu (khoảng 4 giây), qua 5 mức 0,002–0,005%; mỗi mức 40 mẫu, không có đoạn nghỉ và không giới hạn 20 cm. STOP/Space hoặc lỗi bảo vệ có thể dừng sớm. PID không điều khiển motor trong lượt thu này.</p><button id="ident-start" type="button">Thu PWM–encoder 20 ms</button><p id="ident-progress">Chờ kết nối firmware hỗ trợ thu dữ liệu.</p><p>Sau khi nhận đủ 200/200 mẫu, bấm Xuất JSONL. Upload file và bản tune_robot_pi.m mới lên MATLAB Online để tính PI. Không bấm Clear trong lúc đang nhận dữ liệu.</p>';
  after.after(s);this.section=s;s.querySelector('#ident-start').onclick=start;
  s.insertAdjacentHTML('afterbegin','<h3>Đo tốc độ nhỏ nhất / lớn nhất · không tải</h3><p>Nhấc cả hai bánh khỏi sàn và cố định thân xe. Bài đo bỏ qua PID và trần PWM điều khiển tay, quét đến 100% trong khoảng 20 giây, rồi tự dừng. Mỗi mức giữ 1 giây; mức 100% giữ 2 giây. STOP/Space hoặc mất Bluetooth dừng ngay. Không dùng bài này trên sàn.</p><button id="speed-range-start" type="button">Đo min/max · PWM 0–100%</button><p id="speed-range-result">Chờ bài đo. Tốc độ theo encoder; nhỏ nhất là trong các mức PWM đã thử.</p>');
  s.querySelector('#speed-range-start').onclick=startSpeed;
 }
 accept(d){
  const range=d.speed_range;
  if(Array.isArray(range)&&range.length===12&&range.every(Number.isFinite)&&range[11]===1){
   const r=range,diameter=r[10]/1000,rpm=v=>diameter>0?(v/10*60/(Math.PI*diameter)).toFixed(1):'—';
   const wheel=i=>` ${i?'Phải':'Trái'}: nhỏ nhất ${r[4+i]>0?`${(r[4+i]/10).toFixed(1)} mm/s (${rpm(r[4+i])} vòng/phút), PWM ${(r[8+i]/1e6).toFixed(6)}%`:'chưa tìm được mức chạy liên tục'}; tại 100% ${r[2]<200?'chưa đo xong':r[6+i]>0?`${(r[6+i]/10).toFixed(1)} mm/s (${rpm(r[6+i])} vòng/phút)`:'không ghi nhận chuyển động encoder; chưa xác nhận tốc độ motor'}.`;
   this.section.querySelector('#speed-range-result').textContent=(r[0]===1?`Đang đo ${r[2]}/200 · PWM ${(r[3]/1e6).toFixed(6)}%.`:r[1]?`Đã dừng sớm, mã ${r[1]}; chưa có kết quả toàn dải.`:'Đã kết thúc bài đo không tải.')+wheel(0)+wheel(1)+' Nhỏ nhất yêu cầu cả 5 mẫu cuối của mức đều có chuyển động, độ dao động ≤30% hoặc sai số 2 count/mẫu.';
   if(r[2]>=200&&[0,1].some(i=>r[4+i]>0&&r[6+i]>0&&r[8+i]<=40000000&&Math.abs(r[6+i]-r[4+i])<=.05*r[4+i]))
    this.section.querySelector('#speed-range-result').textContent+=' Tốc độ gần như không đổi giữa mức PWM thấp hơn và 100%; cần đối chiếu PWM/encoder trong JSONL trước khi chốt min/max.';
  }
  const el=this.section.querySelector('#ident-progress');
  if(range?.[11]===1)el.textContent='Bài đo min/max dùng mẫu 100 ms, khoảng 20 giây. Kết quả ở trên; xuất JSONL khi truyền xong.';
  if(!range?.[11]&&Array.isArray(d.ident)&&d.ident.length===4){const [id,state,count,reason]=d.ident;
   if(state===1){
    if(id!==this.id){this.id=id;this.rows.clear();}
    el.textContent=`Đang thu lượt #${id}: ${count}/200 mẫu · khoảng ${(count*.02).toFixed(2)}/4,00 giây. Firmware mới giữ PWM liên tục tới đủ 200 mẫu, trừ khi STOP hoặc lỗi bảo vệ.`;
   }
   else if(state===0)el.textContent='Sẵn sàng thu dữ liệu 20 ms.';
   else if(state===2)el.textContent=`Đã dừng motor; đang truyền ${count} mẫu, mã kết thúc ${reason}.`;
  }
  if(d.sysid){const s=d.sysid;if(s.id!==this.id){this.id=s.id;this.rows.clear();}
   s.rows.forEach((_,i)=>this.rows.add(s.offset+i));
   if(s.speed_test){el.textContent=`Dữ liệu đo min/max: đã nhận ${this.rows.size}/${s.total} mẫu · mã ${s.reason}. Xuất JSONL để kiểm tra; không dùng tune_robot_pi cho bài này.`;return;}
   const reasons=['Hoàn tất','STOP/hủy','Đạt giới hạn 200 mm','Mất heartbeat','Vòng lấy mẫu trễ','Khởi tạo thất bại','Encoder nhảy mẫu (firmware cũ: sai chiều/lệch/vượt tốc)','Lỗi UART','Tốc độ encoder vượt 350 mm/s','Encoder đi ngược chiều dự kiến quá 3 mm','Hai bánh lệch quãng đường quá 20 mm'];
   el.textContent=`Đã nhận ${this.rows.size}/${s.total} mẫu lượt #${s.id}. `+(s.state===3&&this.rows.size===s.total?(s.reason===0?'Đã đủ dữ liệu, xuất JSONL để dùng MATLAB.':`Lượt thu dừng sớm: ${reasons[s.reason]||'không rõ'} (mã ${s.reason}). Chưa đủ dữ liệu tune.`):'Đang truyền; chờ nhận đủ mẫu.');
   if(s.speed_warnings>0)el.textContent+=` Ghi nhận tốc độ trên 350 mm/s. Bản firmware mới dừng bảo vệ; không thu lại trước khi kiểm tra nguyên nhân tăng tốc.`;
  }
 }
}
