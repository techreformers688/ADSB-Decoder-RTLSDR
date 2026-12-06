%% ADS-B (1090 MHz, Mode-S DF17) Message Decoder
% Decodes raw Mode-S extended squitter frames in dump1090 --raw format
% (dump1090 produces these from RTL-SDR receiver samples). Pipeline:
%   hex frame -> CRC-24 check -> DF/ICAO/TC -> callsign, altitude,
%   CPR position (global decode), ground velocity & vertical rate.
%
% Author : <Your Name>, ECE, JSS Academy of Technical Education, Noida
% Context: Extends ADS-B work from BEL (Ghaziabad) internship
% Usage  : adsb_decoder                  -> runs on built-in sample frames
%          adsb_decoder('frames.txt')    -> runs on a dump1090 --raw log

function adsb_decoder(logfile)
    if nargin < 1
        % Public reference frames (from "The 1090MHz Riddle")
        frames = {'8D40621D58C382D690C8AC2863A7';   % airborne pos (even)
                  '8D40621D58C386435CC412692AD6';   % airborne pos (odd)
                  '8D4840D6202CC371C32CE0576098';   % identification
                  '8D485020994409940838175B284F'};  % velocity
    else
        txt    = fileread(logfile);
        frames = regexp(txt, '\*([0-9A-Fa-f]{28});', 'tokens');
        frames = cellfun(@(c) c{1}, frames, 'UniformOutput', false);
    end

    tracks = struct();          % per-aircraft state, keyed by ICAO
    nTotal = 0; nValid = 0;

    for k = 1:numel(frames)
        nTotal = nTotal + 1;
        bits = hex2bits(frames{k});

        if ~crc_ok(bits), continue; end         % drop corrupted frames
        df = bin2dec(char(bits(1:5) + '0'));
        if df ~= 17, continue; end              % keep ADS-B only
        nValid = nValid + 1;

        icao = upper(frames{k}(3:8));
        tc   = bin2dec(char(bits(33:37) + '0'));
        key  = ['A' icao];
        if ~isfield(tracks, key)
            tracks.(key) = struct('callsign','', 'alt',NaN, 'lat',NaN, ...
                'lon',NaN, 'spd',NaN, 'hdg',NaN, 'vr',NaN, ...
                'even',[], 'odd',[], 'tEven',0, 'tOdd',0, ...
                'path',zeros(0,2));
        end
        a = tracks.(key);

        if tc >= 1 && tc <= 4                   % identification
            a.callsign = decode_callsign(bits);

        elseif tc >= 9 && tc <= 18              % airborne position
            a.alt = decode_altitude(bits);
            fbit  = bits(54);                   % 0 = even, 1 = odd
            latc  = bin2dec(char(bits(55:71) + '0'));
            lonc  = bin2dec(char(bits(72:88) + '0'));
            if fbit == 0, a.even = [latc lonc]; a.tEven = k;
            else,         a.odd  = [latc lonc]; a.tOdd  = k; end
            if ~isempty(a.even) && ~isempty(a.odd)
                [lat, lon] = cpr_global(a.even, a.odd, a.tEven > a.tOdd);
                if ~isnan(lat)
                    a.lat = lat; a.lon = lon;
                    a.path(end+1,:) = [lat lon];
                end
            end

        elseif tc == 19                         % airborne velocity
            [a.spd, a.hdg, a.vr] = decode_velocity(bits);
        end
        tracks.(key) = a;
    end

    %% Report
    fprintf('Frames read: %d | Valid DF17 (CRC pass): %d\n\n', nTotal, nValid);
    fprintf('%-8s %-9s %9s %10s %11s %8s %8s %9s\n', ...
        'ICAO','Callsign','Alt(ft)','Lat','Lon','Spd(kt)','Hdg','VR(ft/m)');
    ids = fieldnames(tracks);
    for i = 1:numel(ids)
        a = tracks.(ids{i});
        fprintf('%-8s %-9s %9.0f %10.4f %11.4f %8.1f %8.1f %9.0f\n', ...
            ids{i}(2:end), a.callsign, a.alt, a.lat, a.lon, a.spd, a.hdg, a.vr);
    end

    %% Plot decoded positions
    figure; hold on; grid on;
    for i = 1:numel(ids)
        p = tracks.(ids{i}).path;
        if ~isempty(p)
            plot(p(:,2), p(:,1), 'o-', 'DisplayName', ids{i}(2:end));
        end
    end
    xlabel('Longitude (deg)'); ylabel('Latitude (deg)');
    title('ADS-B decoded aircraft positions'); legend show;
end

%% ---------------- helper functions ----------------

function bits = hex2bits(h)
    % 28 hex chars -> 1x112 vector of 0/1
    bits = reshape(dec2bin(hex2dec(num2cell(h)), 4).' - '0', 1, []);
end

function ok = crc_ok(bits)
    % Mode-S CRC-24, generator 0x1FFF409; remainder must be zero for DF17
    G   = [1 1 1 1 1 1 1 1 1 1 1 1 1 0 1 0 0 0 0 0 0 1 0 0 1];
    reg = bits;
    for i = 1:88
        if reg(i)
            reg(i:i+24) = xor(reg(i:i+24), G);
        end
    end
    ok = ~any(reg(89:112));
end

function cs = decode_callsign(bits)
    charset = '#ABCDEFGHIJKLMNOPQRSTUVWXYZ#####_###############0123456789######';
    cs = '';
    for i = 0:7
        idx = bin2dec(char(bits(41+6*i : 46+6*i) + '0'));
        cs(end+1) = charset(idx+1); %#ok<AGROW>
    end
    cs = strtrim(strrep(cs, '_', ' '));
end

function alt = decode_altitude(bits)
    % 12-bit field, Q-bit (bit 48) = 1 -> 25 ft resolution
    if bits(48) == 1
        n   = bin2dec(char([bits(41:47) bits(49:52)] + '0'));
        alt = n*25 - 1000;
    else
        alt = NaN;      % Gillham-coded altitude not handled in this basic version
    end
end

function n = NL(lat)
    % Number of longitude zones for a given latitude
    NZ = 15; lat = abs(lat);
    if lat == 0,      n = 59;
    elseif lat == 87, n = 2;
    elseif lat > 87,  n = 1;
    else
        n = floor(2*pi / acos(1 - (1 - cos(pi/(2*NZ))) / cosd(lat)^2));
    end
end

function [lat, lon] = cpr_global(even, odd, evenIsLatest)
    % Global CPR decode from one even + one odd frame
    lat0 = even(1)/131072; lon0 = even(2)/131072;
    lat1 = odd(1)/131072;  lon1 = odd(2)/131072;

    j    = floor(59*lat0 - 60*lat1 + 0.5);
    rl0  = (360/60) * (mod(j,60) + lat0);
    rl1  = (360/59) * (mod(j,59) + lat1);
    if rl0 >= 270, rl0 = rl0 - 360; end
    if rl1 >= 270, rl1 = rl1 - 360; end

    if NL(rl0) ~= NL(rl1)       % frames straddle a zone boundary
        lat = NaN; lon = NaN; return;
    end

    if evenIsLatest
        lat = rl0; nl = NL(lat); ni = max(nl, 1);
        m   = floor(lon0*(nl-1) - lon1*nl + 0.5);
        lon = (360/ni) * (mod(m,ni) + lon0);
    else
        lat = rl1; nl = NL(lat); ni = max(nl-1, 1);
        m   = floor(lon0*(nl-1) - lon1*nl + 0.5);
        lon = (360/ni) * (mod(m,ni) + lon1);
    end
    if lon >= 180, lon = lon - 360; end
end

function [spd, hdg, vr] = decode_velocity(bits)
    st = bin2dec(char(bits(38:40) + '0'));
    spd = NaN; hdg = NaN; vr = NaN;
    if st ~= 1 && st ~= 2, return; end          % ground-speed subtypes only
    sew = bits(46); vew = bin2dec(char(bits(47:56) + '0')) - 1;
    sns = bits(57); vns = bin2dec(char(bits(58:67) + '0')) - 1;
    if sew, vew = -vew; end                     % 1 = westbound
    if sns, vns = -vns; end                     % 1 = southbound
    spd = hypot(vew, vns);                      % knots
    hdg = mod(atan2d(vew, vns), 360);           % degrees from north
    vr  = (bin2dec(char(bits(70:78) + '0')) - 1) * 64;
    if bits(69), vr = -vr; end                  % 1 = descending
end
