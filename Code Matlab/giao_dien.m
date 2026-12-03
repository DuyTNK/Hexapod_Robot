function hexapod_gui()
% HEXAPOD_GUI  Giao dien dieu khien robot 6 chan qua WiFi cua ESP32-CAM.
%   - Lenh: UDP -> ESP32-CAM (cong 4210) -> UART2 -> STM32
%           Goi tin 4 byte: [0xAA][cmd][speed][checksum = mod(cmd+speed,256)]
%           cmd: 0=Dung 1=Tien 2=Lui 3=Quay trai 4=Quay phai | 16 (0x10)=Lay 1 frame anh
%   - HC-SR04: STM32 -> UART2 -> ESP32-CAM -> UDP -> MATLAB (do thi thoi gian thuc)
%           Goi tin 4 byte: [0xBB][dist_hi][dist_lo][checksum], don vi 0.1 cm (0xFFFF = timeout)
%   - Video: Ho tro UDP :4210 (mac dinh), Capture :80 (TCP) va Stream :81 (uihtml)
%   - Phim: W/S/A/D hoac phim mui ten (giu de di, nha de dung), Space = dung.

%% ---- Cau hinh mac dinh ----
CMD_PORT         = 4210;
SEND_HZ          = 10;            % tan so gui lenh & doc UDP (100ms, du nhanh cho timeout 1000ms)
UDP_FRAME_SEC    = 0.20;          % gioi han ~5 FPS qua UDP de khong nghen dieu khien
CAPTURE_SEC      = 0.15;          % chu ky lay anh /capture (~6.5 FPS)
DEFAULT_IP       = '192.168.4.1'; % IP mac dinh cua ESP32-CAM (AP: HEXAPOD_CAM)
OBSTACLE_CM      = 20.0;          % nguong canh bao vat can (khop voi HEXAPOD_OBSTACLE_STOP_CM)
MAX_POINTS       = 120;           % luu toi da ~120 giay du lieu (1 Hz)
MAX_CAP_ERR      = 3;             % dung thu TCP cam sau 3 loi lien tiep de khong lag dieu khien

%% ---- Trang thai ----
curCmd = uint8(0);
heldKey = '';
udp = [];
espIP = DEFAULT_IP;
connected = false;
streamConfirmed = false;
autoFallbackDone = false;
hasHtmlEvents = false;
connectTick = tic;
t0 = tic;
tData = [];
dData = [];
capErrCount = 0;
tmpFrameFile = fullfile(tempdir, 'hexapod_esp_cam_frame.jpg');
camImageHandle = [];

% Trang thai ghep frame JPEG qua UDP (header 0xCC = 204)
udpFrameId = -1;
udpTotalChunks = 0;
udpChunks = {};
udpGotChunk = [];
udpWaitingFrame = false;
lastFrameReqTick = tic;
udpFramesRx = 0;
camSensorErrMsg = '';

%% ---- Giao dien ----
fig = uifigure('Name','Hexapod Controller (Video + HC-SR04)','Position',[100 100 980 680]);
fig.CloseRequestFcn = @onClose;
fig.WindowKeyPressFcn   = @onKeyDown;
fig.WindowKeyReleaseFcn = @onKeyUp;

main = uigridlayout(fig,[1 2]);
main.ColumnWidth = {'1x',270};

% Cot trai: tren la Video, duoi la Do thi HC-SR04
leftPanel = uigridlayout(main,[2 1]);
leftPanel.RowHeight = {'1x',210};
leftPanel.Padding = [0 0 0 0];
leftPanel.RowSpacing = 8;

camView = uihtml(leftPanel);
camView.Layout.Row = 1;
camView.Layout.Column = 1;
camView.HTMLSource = buildIdleHtml('Chua ket noi Camera');

camAx = uiaxes(leftPanel);
camAx.Layout.Row = 1;
camAx.Layout.Column = 1;
camAx.Color = [0.08 0.08 0.08];
camAx.XTick = [];
camAx.YTick = [];
camAx.Box = 'on';
camAx.Visible = 'off';
camAx.Toolbar.Visible = 'off';

try
    if isprop(camView,'HTMLEventReceivedFcn')
        camView.HTMLEventReceivedFcn = @onCamHtmlEvent;
        hasHtmlEvents = true;
    end
catch
    hasHtmlEvents = false;
end

ax = uiaxes(leftPanel);
ax.Layout.Row = 2;
ax.Layout.Column = 1;
title(ax,'Cam bien khoang cach HC-SR04 (Real-time)');
xlabel(ax,'Thoi gian (s)');
ylabel(ax,'Khoang cach (cm)');
grid(ax,'on');
box(ax,'on');
hold(ax,'on');
xlim(ax,[0 20]);
ylim(ax,[0 100]);
distPlot = plot(ax,NaN,NaN,'-','Color',[0.10 0.45 0.85],'LineWidth',1.8);
yline(ax,OBSTACLE_CM,'--','Color',[0.85 0.20 0.20],'LineWidth',1.2, ...
    'Label','Nguong vat can (20 cm)','LabelHorizontalAlignment','left');

% Cot phai: bang dieu khien
side = uigridlayout(main,[10 1]);
side.RowHeight = {22,28,28,28,28,150,22,40,26,'1x'};

uilabel(side,'Text','IP ESP32-CAM:','FontWeight','bold');
ipField = uieditfield(side,'text','Value',DEFAULT_IP);
btnConn = uibutton(side,'Text','Ket noi','ButtonPushedFcn',@onConnect, ...
    'BackgroundColor',[0.3 0.7 0.4],'FontWeight','bold','FontColor','w');

camRow = uigridlayout(side,[1 2]);
camRow.ColumnWidth = {'1x',75};
camRow.Padding = [0 0 0 0];
camMode = uidropdown(camRow, ...
    'Items',{'UDP :4210 (Khuyen nghi)','Capture :80 (TCP)','Stream :81 (uihtml)'}, ...
    'ItemsData',{'udp','capture','stream'}, ...
    'Value','udp', ...
    'ValueChangedFcn',@onCamModeChanged);
uibutton(camRow,'Text','Tai lai','ButtonPushedFcn',@onRetryCam);

camCtrlRow = uigridlayout(side,[1 2]);
camCtrlRow.ColumnWidth = {'1x',95};
camCtrlRow.Padding = [0 0 0 0];
uibutton(camCtrlRow,'Text','Mo trinh duyet', ...
    'ButtonPushedFcn',@onOpenBrowser);
chkCam = uicheckbox(camCtrlRow,'Text','Bat Video','Value',true, ...
    'ValueChangedFcn',@onCamToggle);

pad = uigridlayout(side,[3 3]);
pad.Padding = [0 0 0 0];
mk = @(txt,r,c,cmd,col) uibutton(pad,'Text',txt,'FontSize',16, ...
    'BackgroundColor',col,'ButtonPushedFcn',@(~,~)setCmd(cmd));
b = mk(char(8593),1,2,1,[0.85 0.9 1]);   b.Layout.Row = 1; b.Layout.Column = 2;
b = mk(char(8630),2,1,3,[0.85 0.9 1]);   b.Layout.Row = 2; b.Layout.Column = 1;
b = mk('STOP',2,2,0,[1 0.45 0.45]);      b.Layout.Row = 2; b.Layout.Column = 2;
b = mk(char(8631),2,3,4,[0.85 0.9 1]);   b.Layout.Row = 2; b.Layout.Column = 3;
b = mk(char(8595),3,2,2,[0.85 0.9 1]);   b.Layout.Row = 3; b.Layout.Column = 2;

spdLabel = uilabel(side,'Text','Toc do: 50%');
spd = uislider(side,'Limits',[0 100],'Value',50,'MajorTicks',[0 50 100], ...
    'ValueChangingFcn',@(~,e)set(spdLabel,'Text',sprintf('Toc do: %d%%',round(e.Value))));
spd.ValueChangedFcn = @(s,~)set(spdLabel,'Text',sprintf('Toc do: %d%%',round(s.Value)));

distLabel = uilabel(side,'Text','HC-SR04: -- cm','FontWeight','bold','FontSize',13, ...
    'FontColor',[0.3 0.3 0.3]);

status = uilabel(side,'Text','Chua ket noi','WordWrap','on','VerticalAlignment','top','FontSize',12);

%% ---- Timers ----
cmdTimer = timer('ExecutionMode','fixedSpacing','Period',1/SEND_HZ, ...
    'BusyMode','drop','TimerFcn',@onTimerTick);

camTimer = timer('ExecutionMode','fixedSpacing','Period',CAPTURE_SEC, ...
    'BusyMode','drop','TimerFcn',@onCaptureTick);

%% ================= Callbacks =================
    function onConnect(~,~)
        if connected
            disconnect(); return;
        end
        espIP = strtrim(ipField.Value);
        try
            udp = udpport("datagram","IPV4");
            connected = true;
            t0 = tic;
            tData = [];
            dData = [];
            camSensorErrMsg = '';
            set(distPlot,'XData',NaN,'YData',NaN);
            xlim(ax,[0 20]);
            ylim(ax,[0 100]);
            distLabel.Text = 'HC-SR04: Dang cho du lieu...';
            distLabel.FontColor = [0.3 0.3 0.3];

            btnConn.Text = 'Ngat ket noi';
            btnConn.BackgroundColor = [0.9 0.5 0.3];

            startCameraView();
            start(cmdTimer);
        catch ME
            status.Text = ['Loi: ' ME.message];
        end
    end

    function disconnect()
        curCmd = uint8(0); heldKey = '';
        sendCmd();
        stopSafe(cmdTimer);
        stopSafe(camTimer);
        if ~isempty(udp), clear udp; udp = []; end
        connected = false;
        streamConfirmed = false;
        autoFallbackDone = false;
        udpWaitingFrame = false;
        btnConn.Text = 'Ket noi';
        btnConn.BackgroundColor = [0.3 0.7 0.4];
        distLabel.Text = 'HC-SR04: -- cm';
        distLabel.FontColor = [0.3 0.3 0.3];
        status.Text = 'Da ngat ket noi';

        camAx.Visible = 'off';
        if ~isempty(camImageHandle) && isvalid(camImageHandle)
            delete(camImageHandle);
        end
        camImageHandle = [];
        camView.Visible = 'on';
        camView.HTMLSource = buildIdleHtml('Da ngat ket noi');
    end

    function startCameraView()
        stopSafe(camTimer);
        streamConfirmed = false;
        autoFallbackDone = false;
        capErrCount = 0;
        udpFrameId = -1;
        udpTotalChunks = 0;
        udpChunks = {};
        udpGotChunk = [];
        udpWaitingFrame = false;
        udpFramesRx = 0;
        camSensorErrMsg = '';
        connectTick = tic;

        if strcmp(camMode.Value,'udp')
            camView.HTMLSource = buildIdleHtml('Che do UDP :4210');
            camView.Visible = 'off';
            camAx.Visible = 'on';
            updateStatus();
        elseif strcmp(camMode.Value,'capture')
            switchToCaptureMode();
        else
            camAx.Visible = 'off';
            camView.Visible = 'on';
            camView.HTMLSource = buildStreamHtml(espIP);
            updateStatus();
        end
    end

    function switchToCaptureMode()
        stopSafe(camTimer);
        autoFallbackDone = true;
        camView.HTMLSource = buildIdleHtml('Che do Capture :80');
        camView.Visible = 'off';
        camAx.Visible = 'on';
        capErrCount = 0;
        updateStatus();
        if connected && strcmp(camTimer.Running,'off')
            start(camTimer);
        end
    end

    function onCamModeChanged(~,~)
        if connected
            startCameraView();
        end
    end

    function onRetryCam(~,~)
        if connected
            startCameraView();
        end
    end

    function onOpenBrowser(~,~)
        ip = strtrim(ipField.Value);
        web(sprintf('http://%s', ip), '-browser');
    end

    function onCamToggle(~,~)
        if connected
            if chkCam.Value
                startCameraView();
            else
                stopSafe(camTimer);
                udpWaitingFrame = false;
                updateStatus();
            end
        end
    end

    function onCamHtmlEvent(~,event)
        if ~connected, return; end
        if strcmp(event.HTMLEventName,'cam_ok')
            streamConfirmed = true;
            updateStatus();
        elseif strcmp(event.HTMLEventName,'cam_err')
            if ~autoFallbackDone
                autoFallbackDone = true;
                status.Text = 'Stream :81 khong tai duoc. Hay thu "UDP :4210" hoac "Capture :80".';
            end
        end
    end

    function onCaptureTick(~,~)
        if ~connected || ~isvalid(fig), return; end
        try
            frame = fetchJpegOverTcp(espIP, 80, tmpFrameFile);
            displayCamFrame(frame);
            capErrCount = 0;
        catch ME
            capErrCount = capErrCount + 1;
            if capErrCount >= MAX_CAP_ERR
                stopSafe(camTimer);
                status.Text = sprintf([ ...
                    'Loi Camera (%s:80):\n%s\n' ...
                    'Hay thu chuyen sang "UDP :4210 (Khuyen nghi)" hoac nap lai ESP-CAM.txt.'], ...
                    espIP, ME.message);
            end
        end
    end

    function displayCamFrame(frame)
        if isempty(frame) || ~isvalid(camAx), return; end
        if isempty(camImageHandle) || ~isvalid(camImageHandle)
            camImageHandle = image(camAx, frame);
            axis(camAx, 'image');
            axis(camAx, 'off');
        else
            set(camImageHandle, 'CData', frame);
        end
    end

    function setCmd(c)
        curCmd = uint8(c);
        sendCmd();
        updateStatus();
    end

    function onTimerTick(~,~)
        sendCmd();
        if chkCam.Value && strcmp(camMode.Value,'udp')
            if (~udpWaitingFrame && toc(lastFrameReqTick) >= UDP_FRAME_SEC) || ...
               (udpWaitingFrame && toc(lastFrameReqTick) > 0.35)
                sendFrameRequest();
            end
        end
        receiveUdpPackets();
    end

    function sendCmd()
        if isempty(udp), return; end
        s = uint8(round(spd.Value));
        if curCmd == 0, s = uint8(0); end
        chk = uint8(mod(double(curCmd) + double(s), 256));
        try
            write(udp, uint8([170 curCmd s chk]), "uint8", espIP, CMD_PORT);
        catch
        end
    end

    function sendFrameRequest()
        if isempty(udp), return; end
        try
            write(udp, uint8([170 16 0 16]), "uint8", espIP, CMD_PORT);
            udpWaitingFrame = true;
            lastFrameReqTick = tic;
        catch
        end
    end

    function receiveUdpPackets()
        if isempty(udp) || ~isvalid(fig), return; end
        try
            updatedDist = false;
            latestJpg = [];
            while udp.NumDatagramsAvailable > 0
                dg = read(udp, 1, "uint8");
                pkt = uint8(dg.Data(:).');
                if isempty(pkt), continue; end

                % 1. Goi tin HC-SR04: [0xBB, hi, lo, chk]
                if numel(pkt) == 4 && pkt(1) == 187 && ...
                   pkt(4) == uint8(mod(double(pkt(2)) + double(pkt(3)), 256))
                    raw = double(pkt(2)) * 256 + double(pkt(3));
                    if raw == 65535
                        distLabel.Text = 'HC-SR04: Ngoai tam / Timeout';
                        distLabel.FontColor = [0.6 0.4 0.1];
                    else
                        distCm = raw / 10.0;
                        tNow = toc(t0);
                        tData(end+1) = tNow; %#ok<AGROW>
                        dData(end+1) = distCm; %#ok<AGROW>
                        if numel(tData) > MAX_POINTS
                            tData = tData(end-MAX_POINTS+1:end);
                            dData = dData(end-MAX_POINTS+1:end);
                        end
                        updatedDist = true;

                        if distCm < OBSTACLE_CM
                            distLabel.Text = sprintf('HC-SR04: %.1f cm (VAT CAN!)', distCm);
                            distLabel.FontColor = [0.85 0.1 0.1];
                        else
                            distLabel.Text = sprintf('HC-SR04: %.1f cm', distCm);
                            distLabel.FontColor = [0.1 0.55 0.2];
                        end
                    end

                % 2. Goi tin manh anh JPEG qua UDP: [0xCC, fid, idx, tot, lenH, lenL, ...]
                elseif numel(pkt) >= 7 && pkt(1) == 204 && strcmp(camMode.Value,'udp')
                    fid  = double(pkt(2));
                    cidx = double(pkt(3)) + 1;
                    tot  = double(pkt(4));
                    plen = double(pkt(5)) * 256 + double(pkt(6));
                    if tot >= 1 && cidx >= 1 && cidx <= tot && numel(pkt) >= (6 + plen)
                        if fid ~= udpFrameId || tot ~= udpTotalChunks
                            udpFrameId = fid;
                            udpTotalChunks = tot;
                            udpChunks = cell(1, tot);
                            udpGotChunk = false(1, tot);
                        end
                        udpChunks{cidx} = pkt(7 : 6 + plen);
                        udpGotChunk(cidx) = true;

                        if all(udpGotChunk)
                            latestJpg = [udpChunks{:}];
                            udpWaitingFrame = false;
                            udpTotalChunks = 0;
                        end
                    end

                % 3. Bao loi cam bien camera tu ESP32-CAM: [0xCD, errCode, 0, chk]
                elseif numel(pkt) == 4 && pkt(1) == 205
                    udpWaitingFrame = false;
                    if pkt(2) == 1
                        camSensorErrMsg = 'ESP-CAM: esp_camera_init() THAT BAI! Kiem tra cap OV2640 & nguon 5V.';
                    else
                        camSensorErrMsg = 'ESP-CAM: esp_camera_fb_get() tra NULL (khong chup duoc anh).';
                    end
                    updateStatus();
                end
            end

            if ~isempty(latestJpg) && chkCam.Value
                try
                    fidOut = fopen(tmpFrameFile, 'wb');
                    if fidOut >= 0
                        fwrite(fidOut, latestJpg, 'uint8');
                        fclose(fidOut);
                        frame = imread(tmpFrameFile);
                        displayCamFrame(frame);
                        udpFramesRx = udpFramesRx + 1;
                        camSensorErrMsg = '';
                        if udpFramesRx == 1
                            updateStatus();
                        end
                    end
                catch
                end
            end

            if updatedDist && ~isempty(tData)
                set(distPlot,'XData',tData,'YData',dData);
                tEnd = tData(end);
                if tEnd > 20
                    xlim(ax,[tEnd - 20, tEnd]);
                else
                    xlim(ax,[0 20]);
                end
                yMax = max([50, max(dData) * 1.15]);
                ylim(ax,[0 yMax]);
            end
        catch
        end
    end

    function onKeyDown(~,e)
        if ~connected, return; end
        switch e.Key
            case {'w','uparrow'},    c = 1;
            case {'s','downarrow'},  c = 2;
            case {'a','leftarrow'},  c = 3;
            case {'d','rightarrow'}, c = 4;
            case 'space',            c = 0;
            otherwise, return;
        end
        % Chan auto-repeat khi giu phim de khong nghen giao dien & Wi-Fi
        if curCmd == uint8(c) && strcmp(heldKey, e.Key)
            return;
        end
        heldKey = e.Key;
        curCmd = uint8(c);
        sendCmd();
        updateStatus();
    end

    function onKeyUp(~,e)
        if strcmp(e.Key, heldKey)
            curCmd = uint8(0);
            heldKey = '';
            sendCmd();
            updateStatus();
        end
    end

    function updateStatus()
        if connected
            if ~isempty(camSensorErrMsg)
                camTxt = camSensorErrMsg;
            elseif strcmp(camMode.Value,'udp')
                if udpFramesRx > 0
                    camTxt = 'UDP :4210 (Dang nhan video)';
                else
                    camTxt = 'UDP :4210 (Dang cho ESP-CAM...)';
                end
            elseif strcmp(camAx.Visible,'on')
                camTxt = 'Capture :80 (TCP)';
            elseif streamConfirmed
                camTxt = 'Stream :81 (MJPEG)';
            else
                camTxt = 'Dang ket noi Camera :81...';
            end
            status.Text = sprintf('Da ket noi: %s\nCamera: %s\nLenh: %s (Toc do: %d%%)', ...
                espIP, camTxt, cmdName(curCmd), round(spd.Value));
        end
    end

    function n = cmdName(c)
        names = {'Dung','Tien','Lui','Quay trai','Quay phai'};
        n = names{double(c)+1};
    end

    function onClose(~,~)
        try
            if connected, disconnect(); end
            stopSafe(cmdTimer); delete(cmdTimer);
            stopSafe(camTimer); delete(camTimer);
        catch
        end
        delete(fig);
    end
end

function img = fetchJpegOverTcp(host, port, tmpFile)
% Lay anh JPEG tu /capture qua TCP thuan (bo qua HTTP Proxy / libcurl)
    try
        c = tcpclient(host, port, 'Timeout', 1.2);
    catch ME
        error('Ket noi TCP %s:%d that bai (%s)', host, port, ME.message);
    end
    cleanup = onCleanup(@() deleteSafe(c)); %#ok<NASGU>

    req = sprintf('GET /capture HTTP/1.1\r\nHost: %s\r\nConnection: close\r\n\r\n', host);
    write(c, uint8(req));

    raw = uint8([]);
    tStart = tic;
    headerEnd = 0;
    contentLen = -1;

    while toc(tStart) < 1.5
        n = c.NumBytesAvailable;
        if n > 0
            raw = [raw, read(c, n, 'uint8')]; %#ok<AGROW>
            if headerEnd == 0
                idx = strfind(char(raw), sprintf('\r\n\r\n'));
                if ~isempty(idx)
                    headerEnd = idx(1) + 3;
                    hdr = char(raw(1:headerEnd));
                    tok = regexp(hdr, 'Content-Length:\s*(\d+)', 'tokens', 'ignorecase');
                    if ~isempty(tok)
                        contentLen = str2double(tok{1}{1});
                    end
                end
            end
            if headerEnd > 0
                bodyLen = numel(raw) - headerEnd;
                if contentLen > 0 && bodyLen >= contentLen
                    break;
                end
                if contentLen < 0 && bodyLen >= 2 && raw(end-1) == 255 && raw(end) == 217
                    break;
                end
            end
        else
            pause(0.005);
        end
    end

    if headerEnd == 0 || numel(raw) <= headerEnd
        error('ESP-CAM ket noi duoc TCP nhung khong tra du lieu /capture');
    end

    jpg = raw(headerEnd+1 : end);
    if contentLen > 0 && numel(jpg) >= contentLen
        jpg = jpg(1:contentLen);
    end

    fid = fopen(tmpFile, 'wb');
    if fid < 0
        error('Khong mo duoc file tam de giai ma JPEG');
    end
    fwrite(fid, jpg, 'uint8');
    fclose(fid);
    img = imread(tmpFile);
end

function stopSafe(t)
    try
        if ~isempty(t) && isvalid(t) && strcmp(t.Running,'on')
            stop(t);
        end
    catch
    end
end

function deleteSafe(obj)
    try
        if ~isempty(obj) && isvalid(obj)
            delete(obj);
        end
    catch
    end
end

function html = buildIdleHtml(textMsg)
    html = sprintf(['<!DOCTYPE html><html><body style="margin:0;background:#1e1e1e;display:flex;' ...
        'justify-content:center;align-items:center;height:100vh;color:#888;font-family:sans-serif;' ...
        'pointer-events:none;user-select:none;"><h3>%s</h3></body></html>'], textMsg);
end

function html = buildStreamHtml(ip)
    html = sprintf([ ...
        '<!DOCTYPE html><html><head><meta charset="utf-8">' ...
        '<meta http-equiv="Cache-Control" content="no-cache, no-store, must-revalidate"></head>' ...
        '<body style="margin:0;background:#000;overflow:hidden;display:flex;justify-content:center;' ...
        'align-items:center;height:100vh;color:#ccc;font-family:sans-serif;pointer-events:none;user-select:none;">' ...
        '<img id="cam" style="width:100%%;height:100%%;object-fit:contain;display:none;" />' ...
        '<div id="msg" style="text-align:center;padding:12px;font-size:14px;">Dang ket noi http://%s:81/stream ...</div>' ...
        '<script>' ...
        'var htmlComp=null, loaded=false, started=false;' ...
        'function setup(c){htmlComp=c; startStream();}' ...
        'function notify(ev,d){try{if(htmlComp){htmlComp.sendEventToMATLAB(ev,d);}}catch(e){}}' ...
        'function startStream(){' ...
        '  if(started) return; started=true;' ...
        '  var img=document.getElementById("cam"), msg=document.getElementById("msg");' ...
        '  var chk=setInterval(function(){' ...
        '    if(img.naturalWidth>0){' ...
        '      loaded=true; clearInterval(chk);' ...
        '      msg.style.display="none"; img.style.display="block";' ...
        '      notify("cam_ok","");' ...
        '    }' ...
        '  },200);' ...
        '  img.onerror=function(){' ...
        '    if(!loaded){' ...
        '      img.style.display="none"; msg.style.display="block";' ...
        '      msg.innerText="Khong tai duoc :81/stream - hay chon UDP :4210 hoac Capture :80.";' ...
        '      notify("cam_err","onerror");' ...
        '    }' ...
        '  };' ...
        '  img.src="http://%s:81/stream";' ...
        '}' ...
        'setTimeout(startStream, 300);' ...
        '</script></body></html>'], ip, ip);
end
