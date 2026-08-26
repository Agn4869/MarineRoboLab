const EARTH_RADIUS_M = 6378137.0;
    const GCJ_A = 6378245.0;
    const GCJ_EE = 0.00669342162296594323;
    const X_PI = Math.PI * 3000.0 / 180.0;
    const BAIDU_LL_BANDS = [86, 60, 45, 30, 15, 0];
    const BAIDU_MC_BANDS = [12890594.86, 8362377.87, 5591021, 3481989.83, 1678043.12, 0];
    const BAIDU_LL_TO_MC = [
      [-0.0015702102444,111320.7020616939,1704480524535203,-10338987376042340,26112667856603880,-35149669176653700,26595700718403920,-10725012454188240,1800819912950474,82.5],
      [0.0008277824516172526,111320.7020463578,647795574.6671607,-4082003173.641316,10774905663.51158,-15171875531.5691,12053065338.62104,-5124939663.577472,913311935.9512032,67.5],
      [0.00337398766765,111320.7020202162,4481351.045890365,-23393751.19931662,79682215.471864,-115964993.2797258,97236791.15605357,-43661946.3376821,8477230.501135234,52.5],
      [0.00220636496208,111320.7020209128,51751.86112841131,3796837.749470245,992013.7397791013,-1221952.21711287,1340652.697009075,-620943.6990984312,144416.9293806241,37.5],
      [-0.0003441963504389372,111320.7020576856,278.2353980772752,2485758.690035394,6070.750963243378,54821.18345352118,9540.606633236,-2710.55326746645,1405.483844121726,22.5],
      [-0.0003218135878613132,111320.7020701615,0.00369383431289,823725.6402795718,0.46104986909093,2351.343141331292,1.58060784298199,8.77738589078284,0.37238884252424,7.45]
    ];
    const BAIDU_MC_TO_LL = [
      [1.410526172116255e-8,8.98305509648872e-6,-1.9939833816331,200.9824383106796,-187.2403703815547,91.6087516669843,-23.38765649603339,2.57121317296198,-0.03801003308653,17337981.2],
      [-7.435856389565537e-9,8.983055097726239e-6,-0.78625201886289,96.32687599759846,-1.85204757529826,-59.36935905485877,47.40033549296737,-16.50741931063887,2.28786674699375,10260144.86],
      [-3.030883460898826e-8,8.98305509983578e-6,0.30071316287616,59.74293618442277,7.357984074871,-25.38371002664745,13.45380521110908,-3.29883767235584,0.32710905363475,6856817.37],
      [-1.981981304930552e-8,8.983055099779535e-6,0.03278182852591,40.31678527705744,0.65659298677277,-4.44255534477492,0.85341911805263,0.12923347998204,-0.04625736007561,4482777.06],
      [3.09191371068437e-9,8.983055096812155e-6,0.00006995724062,23.10934304144901,-0.00023663490511,-0.6321817810242,-0.00663494467273,0.03430082397953,-0.00466043876332,2555164.4],
      [2.890871144776878e-9,8.983055095805407e-6,-3.068298e-8,7.47137025468032,-0.00000353937994,-0.02145144861037,-0.00001234426596199,0.00010322952773,-0.00000323890364,826088.5]
    ];
    const canvas = document.getElementById('chart');
    const context = canvas.getContext('2d');
    const vesselSelect = document.getElementById('vessel-select');
    const statusElement = document.getElementById('status');
    const sidebarToggle = document.getElementById('sidebar-toggle');
    const vesselSearch = document.getElementById('vessel-search');
    const waypointLatitude = document.getElementById('waypoint-latitude');
    const waypointLongitude = document.getElementById('waypoint-longitude');
    const applyWaypointButton = document.getElementById('apply-waypoint');
    const deleteWaypointButton = document.getElementById('delete-waypoint');
    const waypointPopover = document.getElementById('waypoint-popover');
    const vesselPanel = document.getElementById('vessel-panel');
    const obstacleActions = document.getElementById('obstacle-actions');
    const toolButtons = Array.from(document.querySelectorAll('[data-tool]'));
    const fleetCount = document.getElementById('fleet-count');
    const rosLinkState = document.getElementById('ros-link-state');
    const mapSourceState = document.getElementById('map-source-state');
    const headerClock = document.getElementById('header-clock');

    const state = {
      origin: { latitude_deg: 30.0, longitude_deg: 114.0 },
      vessels: [],
      waypoints: [],
      centerEastM: 0,
      centerNorthM: 0,
      pixelsPerMeter: 4,
      fitted: false,
      dragging: false,
      dragStartX: 0,
      dragStartY: 0,
      dragCenterEastM: 0,
      dragCenterNorthM: 0,
      dragDistancePx: 0,
      backgroundRequested: false,
      backgroundFeatures: [],
      tiles: { available: false, min_zoom: 10, max_zoom: 19 },
      tileCache: new Map(),
      selectedWaypointIndex: null,
      hoveredVesselId: null,
      focusedVesselId: null,
      activeTool: 'select',
      obstacleAreas: [],
      obstacleDraft: [],
      pointerX: 0,
      pointerY: 0
    };

    function setStatus(message, kind = '') {
      statusElement.textContent = message;
      statusElement.className = kind;
    }

    function setSidebarCollapsed(collapsed) {
      document.body.classList.toggle('sidebar-collapsed', collapsed);
      sidebarToggle.textContent = collapsed ? '☰' : '‹';
      sidebarToggle.title = collapsed ? '展开控制栏' : '收起控制栏';
      sidebarToggle.setAttribute('aria-expanded', String(!collapsed));
      window.setTimeout(resizeCanvas, 190);
    }

    function setActiveTool(tool) {
      state.activeTool = tool;
      toolButtons.forEach(button => {
        button.classList.toggle('active', button.dataset.tool === tool);
      });
      obstacleActions.hidden = tool !== 'obstacle';
      canvas.style.cursor = tool === 'select' ? 'default'
        : tool === 'obstacle' ? 'cell' : 'crosshair';
      const labels = {
        select: '选择查看',
        target: '目标点工具',
        route: '航线工具',
        obstacle: '障碍区工具'
      };
      setStatus(labels[tool] || '地图工具');
    }

    function colorFor(text) {
      let hash = 0;
      for (const character of text) hash = character.charCodeAt(0) + ((hash << 5) - hash);
      return `hsl(${Math.abs(hash) % 360} 78% 62%)`;
    }

    function outOfChina(longitude, latitude) {
      return longitude < 72.004 || longitude > 137.8347
        || latitude < 0.8293 || latitude > 55.8271;
    }

    function transformLatitude(longitude, latitude) {
      let value = -100 + 2 * longitude + 3 * latitude + 0.2 * latitude * latitude
        + 0.1 * longitude * latitude + 0.2 * Math.sqrt(Math.abs(longitude));
      value += (20 * Math.sin(6 * longitude * Math.PI)
        + 20 * Math.sin(2 * longitude * Math.PI)) * 2 / 3;
      value += (20 * Math.sin(latitude * Math.PI)
        + 40 * Math.sin(latitude / 3 * Math.PI)) * 2 / 3;
      value += (160 * Math.sin(latitude / 12 * Math.PI)
        + 320 * Math.sin(latitude * Math.PI / 30)) * 2 / 3;
      return value;
    }

    function transformLongitude(longitude, latitude) {
      let value = 300 + longitude + 2 * latitude + 0.1 * longitude * longitude
        + 0.1 * longitude * latitude + 0.1 * Math.sqrt(Math.abs(longitude));
      value += (20 * Math.sin(6 * longitude * Math.PI)
        + 20 * Math.sin(2 * longitude * Math.PI)) * 2 / 3;
      value += (20 * Math.sin(longitude * Math.PI)
        + 40 * Math.sin(longitude / 3 * Math.PI)) * 2 / 3;
      value += (150 * Math.sin(longitude / 12 * Math.PI)
        + 300 * Math.sin(longitude / 30 * Math.PI)) * 2 / 3;
      return value;
    }

    function wgs84ToGcj02(longitude, latitude) {
      if (outOfChina(longitude, latitude)) return [longitude, latitude];
      let latitudeOffset = transformLatitude(longitude - 105, latitude - 35);
      let longitudeOffset = transformLongitude(longitude - 105, latitude - 35);
      const latitudeRad = latitude / 180 * Math.PI;
      let magic = Math.sin(latitudeRad);
      magic = 1 - GCJ_EE * magic * magic;
      const rootMagic = Math.sqrt(magic);
      latitudeOffset = latitudeOffset * 180
        / ((GCJ_A * (1 - GCJ_EE)) / (magic * rootMagic) * Math.PI);
      longitudeOffset = longitudeOffset * 180
        / (GCJ_A / rootMagic * Math.cos(latitudeRad) * Math.PI);
      return [longitude + longitudeOffset, latitude + latitudeOffset];
    }

    function gcj02ToWgs84(longitude, latitude) {
      if (outOfChina(longitude, latitude)) return [longitude, latitude];
      const converted = wgs84ToGcj02(longitude, latitude);
      return [longitude * 2 - converted[0], latitude * 2 - converted[1]];
    }

    function gcj02ToBd09(longitude, latitude) {
      const radius = Math.sqrt(longitude * longitude + latitude * latitude)
        + 0.00002 * Math.sin(latitude * X_PI);
      const angle = Math.atan2(latitude, longitude)
        + 0.000003 * Math.cos(longitude * X_PI);
      return [radius * Math.cos(angle) + 0.0065, radius * Math.sin(angle) + 0.006];
    }

    function bd09ToGcj02(longitude, latitude) {
      const x = longitude - 0.0065;
      const y = latitude - 0.006;
      const radius = Math.sqrt(x * x + y * y) - 0.00002 * Math.sin(y * X_PI);
      const angle = Math.atan2(y, x) - 0.000003 * Math.cos(x * X_PI);
      return [radius * Math.cos(angle), radius * Math.sin(angle)];
    }

    function convertBaiduCoordinate(longitude, latitude, coefficients) {
      const x = coefficients[0] + coefficients[1] * Math.abs(longitude);
      const ratio = Math.abs(latitude) / coefficients[9];
      let y = coefficients[2] + coefficients[3] * ratio
        + coefficients[4] * ratio ** 2 + coefficients[5] * ratio ** 3
        + coefficients[6] * ratio ** 4 + coefficients[7] * ratio ** 5
        + coefficients[8] * ratio ** 6;
      return [longitude < 0 ? -x : x, latitude < 0 ? -y : y];
    }

    function bd09ToBaiduMercator(longitude, latitude) {
      const normalizedLongitude = ((longitude + 180) % 360 + 360) % 360 - 180;
      const clampedLatitude = Math.max(-74, Math.min(74, latitude));
      let coefficients = BAIDU_LL_TO_MC[BAIDU_LL_TO_MC.length - 1];
      for (let index = 0; index < BAIDU_LL_BANDS.length; index += 1) {
        if (Math.abs(clampedLatitude) >= BAIDU_LL_BANDS[index]) {
          coefficients = BAIDU_LL_TO_MC[index];
          break;
        }
      }
      return convertBaiduCoordinate(normalizedLongitude, clampedLatitude, coefficients);
    }

    function baiduMercatorToBd09(x, y) {
      let coefficients = BAIDU_MC_TO_LL[BAIDU_MC_TO_LL.length - 1];
      for (let index = 0; index < BAIDU_MC_BANDS.length; index += 1) {
        if (Math.abs(y) >= BAIDU_MC_BANDS[index]) {
          coefficients = BAIDU_MC_TO_LL[index];
          break;
        }
      }
      return convertBaiduCoordinate(x, y, coefficients);
    }

    function wgs84ToBaiduMercator(latitude, longitude) {
      const gcj02 = wgs84ToGcj02(longitude, latitude);
      const bd09 = gcj02ToBd09(gcj02[0], gcj02[1]);
      return bd09ToBaiduMercator(bd09[0], bd09[1]);
    }

    function baiduMercatorToWgs84(x, y) {
      const bd09 = baiduMercatorToBd09(x, y);
      const gcj02 = bd09ToGcj02(bd09[0], bd09[1]);
      const wgs84 = gcj02ToWgs84(gcj02[0], gcj02[1]);
      return { latitude_deg: wgs84[1], longitude_deg: wgs84[0] };
    }

    function geoToWorld(latitudeDeg, longitudeDeg) {
      const originLatitudeRad = state.origin.latitude_deg * Math.PI / 180;
      return {
        eastM: (longitudeDeg - state.origin.longitude_deg) * Math.PI / 180
          * EARTH_RADIUS_M * Math.cos(originLatitudeRad),
        northM: (latitudeDeg - state.origin.latitude_deg) * Math.PI / 180
          * EARTH_RADIUS_M
      };
    }

    function worldToGeo(eastM, northM) {
      const originLatitudeRad = state.origin.latitude_deg * Math.PI / 180;
      return {
        latitude_deg: state.origin.latitude_deg
          + northM / EARTH_RADIUS_M * 180 / Math.PI,
        longitude_deg: state.origin.longitude_deg
          + eastM / (EARTH_RADIUS_M * Math.cos(originLatitudeRad)) * 180 / Math.PI
      };
    }

    function worldToScreen(eastM, northM) {
      return {
        x: canvas.clientWidth / 2 + (eastM - state.centerEastM) * state.pixelsPerMeter,
        y: canvas.clientHeight / 2 - (northM - state.centerNorthM) * state.pixelsPerMeter
      };
    }

    function screenToWorld(x, y) {
      return {
        eastM: state.centerEastM + (x - canvas.clientWidth / 2) / state.pixelsPerMeter,
        northM: state.centerNorthM - (y - canvas.clientHeight / 2) / state.pixelsPerMeter
      };
    }

    function resizeCanvas() {
      const ratio = window.devicePixelRatio || 1;
      const width = Math.max(1, canvas.clientWidth);
      const height = Math.max(1, canvas.clientHeight);
      canvas.width = Math.round(width * ratio);
      canvas.height = Math.round(height * ratio);
      context.setTransform(ratio, 0, 0, ratio, 0, 0);
      drawChart();
    }

    function drawChart() {
      const width = canvas.clientWidth;
      const height = canvas.clientHeight;
      const gradient = context.createLinearGradient(0, 0, 0, height);
      gradient.addColorStop(0, '#0a212c');
      gradient.addColorStop(1, '#06151c');
      context.fillStyle = gradient;
      context.fillRect(0, 0, width, height);
      drawTiles(width, height);
      drawBackground();
      drawGrid(width, height);
      drawOrigin();
      drawTracks();
      drawObstacleAreas();
      drawWaypointPath();
      drawVessels();
      drawNorthArrow(width);
      drawScale(width, height);
      positionWaypointPopover();
    }

    function drawTiles(width, height) {
      if (!state.tiles.available) return;
      const zoom = Math.max(state.tiles.min_zoom, Math.min(
        state.tiles.max_zoom,
        Math.round(18 + Math.log2(state.pixelsPerMeter))
      ));
      const tileSpan = 256 * 2 ** (18 - zoom);
      const corners = [
        screenToWorld(0, 0),
        screenToWorld(width, 0),
        screenToWorld(0, height),
        screenToWorld(width, height)
      ].map(point => {
        const geo = worldToGeo(point.eastM, point.northM);
        return wgs84ToBaiduMercator(geo.latitude_deg, geo.longitude_deg);
      });
      const xValues = corners.map(point => point[0]);
      const yValues = corners.map(point => point[1]);
      const minTileX = Math.floor(Math.min(...xValues) / tileSpan) - 1;
      const maxTileX = Math.floor(Math.max(...xValues) / tileSpan) + 1;
      const minTileY = Math.floor(Math.min(...yValues) / tileSpan) - 1;
      const maxTileY = Math.floor(Math.max(...yValues) / tileSpan) + 1;
      if ((maxTileX - minTileX + 1) * (maxTileY - minTileY + 1) > 100) return;

      context.save();
      context.filter = 'grayscale(0.2) saturate(0.58) brightness(0.56) contrast(1.16) sepia(0.08) hue-rotate(148deg)';
      for (let tileX = minTileX; tileX <= maxTileX; tileX += 1) {
        for (let tileY = minTileY; tileY <= maxTileY; tileY += 1) {
          const key = `${zoom}/${tileX}/${tileY}`;
          const image = tileImage(key);
          if (!image) continue;
          const topLeftGeo = baiduMercatorToWgs84(
            tileX * tileSpan,
            (tileY + 1) * tileSpan
          );
          const bottomRightGeo = baiduMercatorToWgs84(
            (tileX + 1) * tileSpan,
            tileY * tileSpan
          );
          const topLeftWorld = geoToWorld(
            topLeftGeo.latitude_deg,
            topLeftGeo.longitude_deg
          );
          const bottomRightWorld = geoToWorld(
            bottomRightGeo.latitude_deg,
            bottomRightGeo.longitude_deg
          );
          const topLeft = worldToScreen(topLeftWorld.eastM, topLeftWorld.northM);
          const bottomRight = worldToScreen(
            bottomRightWorld.eastM,
            bottomRightWorld.northM
          );
          context.drawImage(
            image,
            topLeft.x,
            topLeft.y,
            bottomRight.x - topLeft.x + 0.6,
            bottomRight.y - topLeft.y + 0.6
          );
        }
      }
      context.restore();
      context.fillStyle = 'rgba(3, 14, 34, 0.42)';
      context.fillRect(0, 0, width, height);
    }

    function tileImage(key) {
      const cached = state.tileCache.get(key);
      if (cached) return cached.status === 'ready' ? cached.image : null;
      if (state.tileCache.size >= 384) {
        const oldestKey = state.tileCache.keys().next().value;
        state.tileCache.delete(oldestKey);
      }
      const image = new Image();
      const entry = { status: 'loading', image };
      state.tileCache.set(key, entry);
      image.onload = () => {
        entry.status = 'ready';
        drawChart();
      };
      image.onerror = () => {
        entry.status = 'missing';
      };
      image.src = `/tiles/${key}.png`;
      return null;
    }

    function drawBackground() {
      for (const feature of state.backgroundFeatures) {
        if (feature.kind === 'polygon') {
          context.beginPath();
          for (const ring of feature.paths) {
            ring.forEach((point, index) => {
              const screen = worldToScreen(point.eastM, point.northM);
              if (index === 0) context.moveTo(screen.x, screen.y);
              else context.lineTo(screen.x, screen.y);
            });
            context.closePath();
          }
          const polygonStyle = {
            water: ['rgba(28, 77, 102, 0.76)', 'rgba(91, 166, 194, 0.62)'],
            building: ['rgba(91, 98, 94, 0.48)', 'rgba(160, 174, 169, 0.42)'],
            green: ['rgba(39, 91, 67, 0.58)', 'rgba(100, 158, 120, 0.45)']
          }[feature.style] || ['rgba(30, 68, 72, 0.72)', 'rgba(109, 166, 166, 0.58)'];
          context.fillStyle = polygonStyle[0];
          context.strokeStyle = polygonStyle[1];
          context.lineWidth = 1;
          context.fill('evenodd');
          context.stroke();
        } else if (feature.kind === 'line') {
          context.beginPath();
          feature.path.forEach((point, index) => {
            const screen = worldToScreen(point.eastM, point.northM);
            if (index === 0) context.moveTo(screen.x, screen.y);
            else context.lineTo(screen.x, screen.y);
          });
          const lineStyle = {
            road_major: ['rgba(238, 188, 91, 0.78)', 2.4, []],
            road: ['rgba(205, 220, 216, 0.45)', 1.1, []],
            waterway: ['rgba(65, 157, 203, 0.82)', 1.8, []],
            railway: ['rgba(183, 190, 190, 0.56)', 1.4, [6, 5]]
          }[feature.style] || ['rgba(82, 163, 196, 0.58)', 1.2, []];
          context.strokeStyle = lineStyle[0];
          context.lineWidth = lineStyle[1];
          context.setLineDash(lineStyle[2]);
          context.stroke();
          context.setLineDash([]);
        } else if (feature.kind === 'point') {
          const screen = worldToScreen(feature.point.eastM, feature.point.northM);
          context.fillStyle = '#ffcf66';
          context.beginPath();
          context.arc(screen.x, screen.y, 3.5, 0, Math.PI * 2);
          context.fill();
          if (feature.name) {
            context.fillStyle = 'rgba(225, 237, 239, 0.8)';
            context.font = '10px sans-serif';
            context.textAlign = 'left';
            context.textBaseline = 'middle';
            context.fillText(feature.name, screen.x + 6, screen.y);
          }
        }
      }
    }

    function drawGrid(width, height) {
      const gridMeters = niceDistance(95 / state.pixelsPerMeter);
      const halfEast = width / (2 * state.pixelsPerMeter);
      const halfNorth = height / (2 * state.pixelsPerMeter);
      const minEast = state.centerEastM - halfEast;
      const maxEast = state.centerEastM + halfEast;
      const minNorth = state.centerNorthM - halfNorth;
      const maxNorth = state.centerNorthM + halfNorth;
      context.lineWidth = 1;
      context.strokeStyle = 'rgba(131, 180, 191, 0.14)';
      context.fillStyle = 'rgba(165, 197, 203, 0.55)';
      context.font = '11px Consolas, monospace';
      context.textAlign = 'left';
      context.textBaseline = 'top';

      for (let east = Math.floor(minEast / gridMeters) * gridMeters;
        east <= maxEast; east += gridMeters) {
        const screen = worldToScreen(east, 0);
        context.beginPath();
        context.moveTo(screen.x, 0);
        context.lineTo(screen.x, height);
        context.stroke();
        context.fillText(`E ${formatMeters(east)}`, screen.x + 5, 7);
      }
      for (let north = Math.floor(minNorth / gridMeters) * gridMeters;
        north <= maxNorth; north += gridMeters) {
        const screen = worldToScreen(0, north);
        context.beginPath();
        context.moveTo(0, screen.y);
        context.lineTo(width, screen.y);
        context.stroke();
        context.fillText(`N ${formatMeters(north)}`, 8, screen.y + 5);
      }
    }

    function drawOrigin() {
      const origin = worldToScreen(0, 0);
      context.strokeStyle = 'rgba(76, 224, 179, 0.5)';
      context.lineWidth = 1.5;
      context.beginPath();
      context.moveTo(origin.x - 10, origin.y);
      context.lineTo(origin.x + 10, origin.y);
      context.moveTo(origin.x, origin.y - 10);
      context.lineTo(origin.x, origin.y + 10);
      context.stroke();
    }

    function drawTracks() {
      for (const vessel of state.vessels) {
        if (vessel.track.length < 2) continue;
        context.strokeStyle = colorFor(vessel.vessel_id);
        context.globalAlpha = 0.68;
        context.lineWidth = 2;
        context.beginPath();
        vessel.track.forEach((point, index) => {
          const world = geoToWorld(point[1], point[0]);
          const screen = worldToScreen(world.eastM, world.northM);
          if (index === 0) context.moveTo(screen.x, screen.y);
          else context.lineTo(screen.x, screen.y);
        });
        context.stroke();
        context.globalAlpha = 1;
      }
    }

    function drawVessels() {
      for (const vessel of state.vessels) {
        const world = geoToWorld(vessel.latitude_deg, vessel.longitude_deg);
        const screen = worldToScreen(world.eastM, world.northM);
        const angle = vessel.heading_deg * Math.PI / 180;
        const forwardX = Math.sin(angle);
        const forwardY = -Math.cos(angle);
        const rightX = Math.cos(angle);
        const rightY = Math.sin(angle);
        const size = 15;
        if (vessel.vessel_id === state.focusedVesselId) {
          context.strokeStyle = '#ffffff';
          context.lineWidth = 2;
          context.beginPath();
          context.arc(screen.x, screen.y, 22, 0, Math.PI * 2);
          context.stroke();
        }
        context.fillStyle = colorFor(vessel.vessel_id);
        context.strokeStyle = 'rgba(255,255,255,0.9)';
        context.lineWidth = 1.2;
        context.beginPath();
        context.moveTo(screen.x + forwardX * size, screen.y + forwardY * size);
        context.lineTo(
          screen.x - forwardX * size * 0.7 + rightX * size * 0.65,
          screen.y - forwardY * size * 0.7 + rightY * size * 0.65
        );
        context.lineTo(
          screen.x - forwardX * size * 0.25,
          screen.y - forwardY * size * 0.25
        );
        context.lineTo(
          screen.x - forwardX * size * 0.7 - rightX * size * 0.65,
          screen.y - forwardY * size * 0.7 - rightY * size * 0.65
        );
        context.closePath();
        context.fill();
        context.stroke();

      }
      const hovered = state.vessels.find(
        vessel => vessel.vessel_id === state.hoveredVesselId
      );
      if (hovered && hovered.vessel_id !== state.focusedVesselId) {
        drawVesselTooltip(hovered);
      }
    }

    function drawVesselTooltip(vessel) {
      const world = geoToWorld(vessel.latitude_deg, vessel.longitude_deg);
      const screen = worldToScreen(world.eastM, world.northM);
      const width = 218;
      const height = 122;
      const left = Math.max(10, Math.min(canvas.clientWidth - width - 10, screen.x - width / 2));
      const top = screen.y > height + 34 ? screen.y - height - 27 : screen.y + 28;
      context.save();
      context.shadowColor = 'rgba(0, 0, 0, 0.45)';
      context.shadowBlur = 18;
      context.fillStyle = 'rgba(4, 20, 27, 0.94)';
      context.strokeStyle = colorFor(vessel.vessel_id);
      context.lineWidth = 1.2;
      context.beginPath();
      context.roundRect(left, top, width, height, 10);
      context.fill();
      context.stroke();
      context.shadowBlur = 0;

      context.fillStyle = '#f1f7f8';
      context.font = '700 13px Bahnschrift, sans-serif';
      context.textAlign = 'left';
      context.textBaseline = 'top';
      context.fillText(vessel.vessel_id, left + 13, top + 11);
      context.fillStyle = vessel.age_s <= 3 ? '#4ce0b3' : '#ffbd59';
      context.font = '11px Consolas, monospace';
      context.textAlign = 'right';
      context.fillText(`更新 ${vessel.age_s.toFixed(1)} s`, left + width - 13, top + 12);

      const rows = [
        ['纬度', vessel.latitude_deg.toFixed(6)],
        ['经度', vessel.longitude_deg.toFixed(6)],
        ['航向 / 航速', `${vessel.heading_deg.toFixed(1)}°  ·  ${vessel.speed_m_s.toFixed(2)} m/s`]
      ];
      context.font = '11px "Microsoft YaHei", sans-serif';
      rows.forEach((row, index) => {
        const y = top + 40 + index * 23;
        context.fillStyle = '#829da4';
        context.textAlign = 'left';
        context.fillText(row[0], left + 13, y);
        context.fillStyle = '#e5f0f2';
        context.font = '11px Consolas, monospace';
        context.textAlign = 'right';
        context.fillText(row[1], left + width - 13, y);
        context.font = '11px "Microsoft YaHei", sans-serif';
      });
      context.restore();
    }

    function drawObstacleAreas() {
      const drawPolygon = (points, draft = false) => {
        if (points.length === 0) return;
        context.save();
        context.beginPath();
        points.forEach((point, index) => {
          const world = geoToWorld(point.latitude_deg, point.longitude_deg);
          const screen = worldToScreen(world.eastM, world.northM);
          if (index === 0) context.moveTo(screen.x, screen.y);
          else context.lineTo(screen.x, screen.y);
        });
        if (!draft && points.length >= 3) context.closePath();
        context.strokeStyle = draft ? '#ffbd59' : '#ff6b57';
        context.fillStyle = draft ? 'rgba(255, 189, 89, 0.10)' : 'rgba(255, 75, 61, 0.20)';
        context.lineWidth = 2;
        context.setLineDash(draft ? [6, 5] : []);
        if (points.length >= 3) context.fill();
        context.stroke();
        context.setLineDash([]);
        points.forEach(point => {
          const world = geoToWorld(point.latitude_deg, point.longitude_deg);
          const screen = worldToScreen(world.eastM, world.northM);
          context.fillStyle = draft ? '#ffbd59' : '#ff6b57';
          context.beginPath();
          context.arc(screen.x, screen.y, 4.5, 0, Math.PI * 2);
          context.fill();
        });
        context.restore();
      };
      state.obstacleAreas.forEach(points => drawPolygon(points));
      drawPolygon(state.obstacleDraft, true);
    }

    function drawWaypointPath() {
      if (state.waypoints.length === 0) return;
      context.strokeStyle = '#ff8f5b';
      context.fillStyle = '#ff8f5b';
      context.lineWidth = 2.5;
      context.setLineDash([8, 7]);
      context.beginPath();
      state.waypoints.forEach((point, index) => {
        const world = geoToWorld(point.latitude_deg, point.longitude_deg);
        const screen = worldToScreen(world.eastM, world.northM);
        if (index === 0) context.moveTo(screen.x, screen.y);
        else context.lineTo(screen.x, screen.y);
      });
      context.stroke();
      context.setLineDash([]);

      state.waypoints.forEach((point, index) => {
        const world = geoToWorld(point.latitude_deg, point.longitude_deg);
        const screen = worldToScreen(world.eastM, world.northM);
        if (index === state.selectedWaypointIndex) {
          context.strokeStyle = '#fff2db';
          context.lineWidth = 2;
          context.beginPath();
          context.arc(screen.x, screen.y, 15, 0, Math.PI * 2);
          context.stroke();
        }
        context.fillStyle = '#ff8f5b';
        context.beginPath();
        context.arc(screen.x, screen.y, 11, 0, Math.PI * 2);
        context.fill();
        context.fillStyle = '#122027';
        context.font = '700 11px sans-serif';
        context.textAlign = 'center';
        context.textBaseline = 'middle';
        context.fillText(String(index + 1), screen.x, screen.y + 0.5);
      });
    }

    function drawNorthArrow(width) {
      const x = width - 42;
      const y = 78;
      context.fillStyle = '#e8f2f3';
      context.strokeStyle = 'rgba(255,255,255,0.45)';
      context.lineWidth = 1;
      context.beginPath();
      context.moveTo(x, y - 29);
      context.lineTo(x + 8, y - 8);
      context.lineTo(x, y - 14);
      context.lineTo(x - 8, y - 8);
      context.closePath();
      context.fill();
      context.fillStyle = '#a9bdc2';
      context.font = '700 12px sans-serif';
      context.textAlign = 'center';
      context.fillText('N', x, y);
    }

    function drawScale(width, height) {
      const meters = niceDistance(120 / state.pixelsPerMeter);
      const pixels = meters * state.pixelsPerMeter;
      const x = width - pixels - 28;
      const y = height - 28;
      context.strokeStyle = '#dcebed';
      context.lineWidth = 2;
      context.beginPath();
      context.moveTo(x, y - 5);
      context.lineTo(x, y + 5);
      context.moveTo(x, y);
      context.lineTo(x + pixels, y);
      context.moveTo(x + pixels, y - 5);
      context.lineTo(x + pixels, y + 5);
      context.stroke();
      context.fillStyle = '#dcebed';
      context.font = '11px Consolas, monospace';
      context.textAlign = 'center';
      context.textBaseline = 'bottom';
      context.fillText(formatMeters(meters), x + pixels / 2, y - 5);
    }

    function niceDistance(value) {
      const exponent = Math.floor(Math.log10(Math.max(value, 1e-9)));
      const fraction = value / Math.pow(10, exponent);
      const niceFraction = fraction <= 1 ? 1 : fraction <= 2 ? 2 : fraction <= 5 ? 5 : 10;
      return niceFraction * Math.pow(10, exponent);
    }

    function formatMeters(value) {
      if (Math.abs(value) >= 1000) return `${(value / 1000).toFixed(1)} km`;
      return `${Math.round(value)} m`;
    }

    function fitFleet() {
      if (state.vessels.length === 0) {
        state.centerEastM = 0;
        state.centerNorthM = 0;
        state.pixelsPerMeter = 4;
        drawChart();
        return;
      }
      const worlds = state.vessels.map(vessel =>
        geoToWorld(vessel.latitude_deg, vessel.longitude_deg));
      const eastValues = worlds.map(point => point.eastM);
      const northValues = worlds.map(point => point.northM);
      const minEast = Math.min(...eastValues);
      const maxEast = Math.max(...eastValues);
      const minNorth = Math.min(...northValues);
      const maxNorth = Math.max(...northValues);
      state.centerEastM = (minEast + maxEast) / 2;
      state.centerNorthM = (minNorth + maxNorth) / 2;
      const minimumSpan = state.vessels.length === 1 ? 1800 : 200;
      const spanEast = Math.max(minimumSpan, maxEast - minEast + 160);
      const spanNorth = Math.max(minimumSpan, maxNorth - minNorth + 160);
      state.pixelsPerMeter = Math.max(0.02, Math.min(
        20,
        canvas.clientWidth / spanEast,
        canvas.clientHeight / spanNorth
      ));
      state.fitted = true;
      drawChart();
    }

    function findVesselAtScreen(x, y, radius = 20) {
      let nearest = null;
      let nearestDistance = radius;
      for (const vessel of state.vessels) {
        const world = geoToWorld(vessel.latitude_deg, vessel.longitude_deg);
        const screen = worldToScreen(world.eastM, world.northM);
        const distance = Math.hypot(screen.x - x, screen.y - y);
        if (distance <= nearestDistance) {
          nearest = vessel;
          nearestDistance = distance;
        }
      }
      return nearest;
    }

    function findWaypointAtScreen(x, y, radius = 15) {
      let nearestIndex = null;
      let nearestDistance = radius;
      state.waypoints.forEach((point, index) => {
        const world = geoToWorld(point.latitude_deg, point.longitude_deg);
        const screen = worldToScreen(world.eastM, world.northM);
        const distance = Math.hypot(screen.x - x, screen.y - y);
        if (distance <= nearestDistance) {
          nearestIndex = index;
          nearestDistance = distance;
        }
      });
      return nearestIndex;
    }

    function focusVessel(vesselId, centerMap = false) {
      const vessel = state.vessels.find(item => item.vessel_id === vesselId);
      if (!vessel) return false;
      if (centerMap) {
        const world = geoToWorld(vessel.latitude_deg, vessel.longitude_deg);
        state.centerEastM = world.eastM;
        state.centerNorthM = world.northM;
        state.pixelsPerMeter = Math.max(0.25, Math.min(0.8, state.pixelsPerMeter));
        state.fitted = true;
      }
      state.focusedVesselId = vessel.vessel_id;
      vesselSelect.value = vessel.vessel_id;
      vesselSearch.value = vessel.vessel_id;
      state.hoveredVesselId = vessel.vessel_id;
      updateSelectedMetrics();
      drawChart();
      setStatus(`${centerMap ? '已定位' : '已选中'} ${vessel.vessel_id}。`, 'good');
      return true;
    }

    function locateVessel(vesselId) {
      return focusVessel(vesselId, true);
    }

    function closeVesselPanel() {
      state.focusedVesselId = null;
      state.hoveredVesselId = null;
      updateSelectedMetrics();
      drawChart();
    }

    function locateFromSearch() {
      const query = vesselSearch.value.trim().toLowerCase();
      if (!query) {
        setStatus('请输入船舶编号。', 'bad');
        return;
      }
      let vessel = state.vessels.find(
        item => item.vessel_id.toLowerCase() === query
      );
      if (!vessel) {
        const candidates = state.vessels.filter(
          item => item.vessel_id.toLowerCase().includes(query)
        );
        if (candidates.length === 1) vessel = candidates[0];
      }
      if (!vessel || !locateVessel(vessel.vessel_id)) {
        setStatus(`未找到船舶：${vesselSearch.value.trim()}`, 'bad');
      }
    }

    function selectWaypoint(index) {
      state.selectedWaypointIndex = index;
      updateWaypointEditor();
      drawChart();
    }

    function positionWaypointPopover() {
      const index = state.selectedWaypointIndex;
      const point = Number.isInteger(index) ? state.waypoints[index] : null;
      if (!point || waypointPopover.hidden) return;
      const world = geoToWorld(point.latitude_deg, point.longitude_deg);
      const screen = worldToScreen(world.eastM, world.northM);
      const width = waypointPopover.offsetWidth || 270;
      const height = waypointPopover.offsetHeight || 250;
      let left = screen.x + 18;
      if (left + width > canvas.clientWidth - 12) left = screen.x - width - 18;
      left = Math.max(64, Math.min(canvas.clientWidth - width - 12, left));
      const top = Math.max(12, Math.min(canvas.clientHeight - height - 12, screen.y - 24));
      waypointPopover.style.left = `${left}px`;
      waypointPopover.style.top = `${top}px`;
    }

    function updateWaypointEditor() {
      const index = state.selectedWaypointIndex;
      const point = Number.isInteger(index) ? state.waypoints[index] : null;
      const enabled = Boolean(point);
      document.getElementById('waypoint-index').textContent = enabled
        ? `目标点 WP ${index + 1}` : '目标点';
      waypointPopover.hidden = !enabled;
      waypointLatitude.value = enabled ? point.latitude_deg.toFixed(7) : '';
      waypointLongitude.value = enabled ? point.longitude_deg.toFixed(7) : '';
      if (enabled) positionWaypointPopover();
    }

    function closeWaypointEditor() {
      state.selectedWaypointIndex = null;
      updateWaypointEditor();
      drawChart();
    }

    function applyWaypointCorrection() {
      const index = state.selectedWaypointIndex;
      if (!Number.isInteger(index) || !state.waypoints[index]) return;
      const latitude = Number(waypointLatitude.value);
      const longitude = Number(waypointLongitude.value);
      if (!Number.isFinite(latitude) || !Number.isFinite(longitude)
        || latitude < -90 || latitude > 90 || longitude < -180 || longitude > 180) {
        setStatus('请输入有效的 WGS84 经纬度。', 'bad');
        return;
      }
      state.waypoints[index] = {
        latitude_deg: latitude,
        longitude_deg: longitude
      };
      updateWaypointEditor();
      drawChart();
      setStatus(`WP ${index + 1} 坐标已修正，发布后生效。`, 'good');
    }

    function deleteSelectedWaypoint() {
      const index = state.selectedWaypointIndex;
      if (!Number.isInteger(index) || !state.waypoints[index]) return;
      state.waypoints.splice(index, 1);
      state.selectedWaypointIndex = null;
      updateWaypointEditor();
      drawChart();
      setStatus(`已删除 WP ${index + 1}。`);
    }

    function handleMapClick(x, y) {
      if (state.activeTool === 'select') {
        const vessel = findVesselAtScreen(x, y);
        if (vessel) {
          focusVessel(vessel.vessel_id, false);
          return;
        }
        const waypointIndex = findWaypointAtScreen(x, y);
        if (waypointIndex !== null) {
          selectWaypoint(waypointIndex);
          setStatus(`已选择 WP ${waypointIndex + 1}。`);
          return;
        }
        closeWaypointEditor();
        return;
      }
      if (state.activeTool === 'target') {
        addTargetAtScreen(x, y);
      } else if (state.activeTool === 'route') {
        addWaypointAtScreen(x, y);
      } else if (state.activeTool === 'obstacle') {
        addObstacleVertexAtScreen(x, y);
      }
    }

    function addTargetAtScreen(x, y) {
      const world = screenToWorld(x, y);
      state.waypoints = [worldToGeo(world.eastM, world.northM)];
      state.selectedWaypointIndex = 0;
      updateWaypointEditor();
      setActiveTool('select');
      setStatus('目标点已建立。');
      drawChart();
    }

    function addWaypointAtScreen(x, y) {
      const world = screenToWorld(x, y);
      state.waypoints.push(worldToGeo(world.eastM, world.northM));
      state.selectedWaypointIndex = state.waypoints.length - 1;
      updateWaypointEditor();
      setStatus(`已添加 ${state.waypoints.length} 个航点。`);
      drawChart();
    }

    function addObstacleVertexAtScreen(x, y) {
      const world = screenToWorld(x, y);
      state.obstacleDraft.push(worldToGeo(world.eastM, world.northM));
      setStatus(`障碍区已添加 ${state.obstacleDraft.length} 个边界点。`);
      drawChart();
    }

    function completeObstacleArea() {
      if (state.obstacleDraft.length < 3) {
        setStatus('障碍区至少需要 3 个边界点。', 'bad');
        return;
      }
      state.obstacleAreas.push(state.obstacleDraft.slice());
      state.obstacleDraft = [];
      setActiveTool('select');
      setStatus('障碍区已完成；当前仅在网页中显示。', 'good');
      drawChart();
    }

    function clearObstacleAreas() {
      state.obstacleAreas = [];
      state.obstacleDraft = [];
      setActiveTool('select');
      setStatus('障碍区已清除。');
      drawChart();
    }

    function clearWaypoints() {
      state.waypoints = [];
      state.selectedWaypointIndex = null;
      updateWaypointEditor();
      setStatus('航点已清空。');
      drawChart();
    }

    async function publishWaypoints() {
      const vesselId = vesselSelect.value;
      if (!vesselId || state.waypoints.length === 0) {
        setStatus('请先选择船舶并在坐标图上添加航点。', 'bad');
        return;
      }
      try {
        const response = await fetch(
          `/api/v1/vessels/${encodeURIComponent(vesselId)}/waypoints`, {
          method: 'POST',
          headers: { 'Content-Type': 'application/json' },
          body: JSON.stringify({ points: state.waypoints })
        });
        const result = await response.json();
        if (!response.ok) throw new Error(result.error || '发布失败');
        setStatus(`已接受 ${vesselId} 的 ${result.waypoint_count} 个航点。`, 'good');
      } catch (error) {
        setStatus(`航点发布失败：${error.message}`, 'bad');
      }
    }

    async function refreshState() {
      try {
        const response = await fetch('/api/v1/state', { cache: 'no-store' });
        if (!response.ok) throw new Error(`HTTP ${response.status}`);
        const data = await response.json();
        rosLinkState.dataset.state = 'online';
        rosLinkState.querySelector('strong').textContent = '链路正常';
        state.origin = data.origin;
        state.vessels = data.vessels;
        const nextTiles = data.tiles || { available: false, min_zoom: 10, max_zoom: 19 };
        if (JSON.stringify(nextTiles) !== JSON.stringify(state.tiles)) {
          state.tileCache.clear();
          state.tiles = nextTiles;
        }
        if (data.background_available && !state.backgroundRequested) {
          state.backgroundRequested = true;
          loadBackground();
        }
        mapSourceState.textContent = data.tiles?.available
          ? 'MAP / LOCAL TILES'
          : data.background_available ? 'MAP / GEOJSON' : 'MAP / ENU GRID';
        updateVesselOptions(data.vessel_ids);
        updateFleetList();
        updateSelectedMetrics();
        if (!state.fitted && state.vessels.length > 0) fitFleet();
        else drawChart();
      } catch (error) {
        rosLinkState.dataset.state = 'offline';
        rosLinkState.querySelector('strong').textContent = '连接中断';
        setStatus(`ROS 2 状态服务不可用：${error.message}`, 'bad');
      }
    }

    async function loadBackground() {
      try {
        const response = await fetch('/api/v1/background', { cache: 'no-store' });
        if (!response.ok) throw new Error(`HTTP ${response.status}`);
        const document = await response.json();
        state.backgroundFeatures = projectGeoJson(document);
        drawChart();
      } catch (error) {
        setStatus(`本地地理层读取失败：${error.message}`, 'bad');
      }
    }

    function projectGeoJson(document) {
      const features = [];
      if (document.type === 'FeatureCollection') {
        for (const feature of document.features || []) {
          collectGeometry(feature.geometry, feature.properties || {}, features);
        }
      } else if (document.type === 'Feature') {
        collectGeometry(document.geometry, document.properties || {}, features);
      } else {
        collectGeometry(document, {}, features);
      }
      return features;
    }

    function collectGeometry(geometry, properties, target) {
      if (!geometry) return;
      const project = coordinate => geoToWorld(coordinate[1], coordinate[0]);
      const style = properties.map_style || '';
      const name = properties.name || '';
      if (geometry.type === 'Polygon') {
        target.push({
          kind: 'polygon',
          paths: geometry.coordinates.map(ring => ring.map(project)),
          style,
          name
        });
      } else if (geometry.type === 'MultiPolygon') {
        for (const polygon of geometry.coordinates) {
          target.push({
            kind: 'polygon',
            paths: polygon.map(ring => ring.map(project)),
            style,
            name
          });
        }
      } else if (geometry.type === 'LineString') {
        target.push({
          kind: 'line',
          path: geometry.coordinates.map(project),
          style,
          name
        });
      } else if (geometry.type === 'MultiLineString') {
        for (const line of geometry.coordinates) {
          target.push({ kind: 'line', path: line.map(project), style, name });
        }
      } else if (geometry.type === 'Point') {
        target.push({
          kind: 'point',
          point: project(geometry.coordinates),
          style,
          name
        });
      } else if (geometry.type === 'MultiPoint') {
        for (const point of geometry.coordinates) {
          target.push({ kind: 'point', point: project(point), style, name });
        }
      } else if (geometry.type === 'GeometryCollection') {
        for (const child of geometry.geometries || []) {
          collectGeometry(child, properties, target);
        }
      }
    }

    function updateVesselOptions(vesselIds) {
      for (const select of [vesselSelect, vesselSearch]) {
        const selected = select.value;
        const current = Array.from(select.options).map(option => option.value);
        if (JSON.stringify(current) === JSON.stringify(vesselIds)) continue;
        select.replaceChildren();
        for (const vesselId of vesselIds) {
          const option = document.createElement('option');
          option.value = vesselId;
          option.textContent = vesselId;
          select.appendChild(option);
        }
        if (vesselIds.includes(selected)) select.value = selected;
      }
    }

    function updateSelectedMetrics() {
      const selected = state.vessels.find(
        vessel => vessel.vessel_id === state.focusedVesselId
      );
      if (!selected) state.focusedVesselId = null;
      vesselPanel.hidden = !selected;
      document.getElementById('focused-vessel-id').textContent = selected
        ? selected.vessel_id : '船舶';
      document.getElementById('vessel-age').textContent = selected
        ? `更新 ${selected.age_s.toFixed(1)} s` : '--';
      document.getElementById('latitude').textContent = selected ? selected.latitude_deg.toFixed(6) : '--';
      document.getElementById('longitude').textContent = selected ? selected.longitude_deg.toFixed(6) : '--';
      document.getElementById('heading').textContent = selected ? `${selected.heading_deg.toFixed(1)}°` : '--';
      document.getElementById('speed').textContent = selected ? `${selected.speed_m_s.toFixed(2)} m/s` : '--';
    }

    function updateFleetList() {
      fleetCount.textContent = String(state.vessels.length).padStart(2, '0');
    }

    canvas.addEventListener('pointerdown', event => {
      state.dragging = true;
      state.hoveredVesselId = null;
      state.dragStartX = event.offsetX;
      state.dragStartY = event.offsetY;
      state.dragCenterEastM = state.centerEastM;
      state.dragCenterNorthM = state.centerNorthM;
      state.dragDistancePx = 0;
      canvas.style.cursor = 'grabbing';
      canvas.setPointerCapture(event.pointerId);
    });

    canvas.addEventListener('pointermove', event => {
      state.pointerX = event.offsetX;
      state.pointerY = event.offsetY;
      if (!state.dragging) {
        if (state.activeTool !== 'select') {
          state.hoveredVesselId = null;
          canvas.style.cursor = state.activeTool === 'obstacle' ? 'cell' : 'crosshair';
          return;
        }
        const hovered = findVesselAtScreen(event.offsetX, event.offsetY);
        const hoveredId = hovered ? hovered.vessel_id : null;
        const overWaypoint = findWaypointAtScreen(event.offsetX, event.offsetY) !== null;
        canvas.style.cursor = hovered || overWaypoint ? 'pointer' : 'crosshair';
        if (hoveredId !== state.hoveredVesselId) {
          state.hoveredVesselId = hoveredId;
          drawChart();
        }
        return;
      }
      const deltaX = event.offsetX - state.dragStartX;
      const deltaY = event.offsetY - state.dragStartY;
      state.dragDistancePx = Math.max(state.dragDistancePx, Math.hypot(deltaX, deltaY));
      state.centerEastM = state.dragCenterEastM - deltaX / state.pixelsPerMeter;
      state.centerNorthM = state.dragCenterNorthM + deltaY / state.pixelsPerMeter;
      state.fitted = true;
      drawChart();
    });

    canvas.addEventListener('pointerup', event => {
      if (!state.dragging) return;
      state.dragging = false;
      canvas.releasePointerCapture(event.pointerId);
      canvas.style.cursor = state.activeTool === 'select' ? 'default'
        : state.activeTool === 'obstacle' ? 'cell' : 'crosshair';
      if (state.dragDistancePx < 4) handleMapClick(event.offsetX, event.offsetY);
    });

    canvas.addEventListener('pointerleave', () => {
      if (state.dragging) return;
      state.hoveredVesselId = null;
      canvas.style.cursor = state.activeTool === 'select' ? 'default'
        : state.activeTool === 'obstacle' ? 'cell' : 'crosshair';
      drawChart();
    });

    canvas.addEventListener('wheel', event => {
      event.preventDefault();
      const before = screenToWorld(event.offsetX, event.offsetY);
      const factor = Math.exp(-event.deltaY * 0.0012);
      state.pixelsPerMeter = Math.max(0.005, Math.min(100, state.pixelsPerMeter * factor));
      const after = screenToWorld(event.offsetX, event.offsetY);
      state.centerEastM += before.eastM - after.eastM;
      state.centerNorthM += before.northM - after.northM;
      state.fitted = true;
      drawChart();
    }, { passive: false });

    document.getElementById('publish-button').addEventListener('click', publishWaypoints);
    document.getElementById('clear-button').addEventListener('click', clearWaypoints);
    document.getElementById('center-button').addEventListener('click', fitFleet);
    toolButtons.forEach(button => {
      button.addEventListener('click', () => setActiveTool(button.dataset.tool));
    });
    document.getElementById('complete-obstacle').addEventListener('click', completeObstacleArea);
    document.getElementById('clear-obstacles').addEventListener('click', clearObstacleAreas);
    sidebarToggle.addEventListener('click', () => {
      setSidebarCollapsed(!document.body.classList.contains('sidebar-collapsed'));
    });
    document.getElementById('locate-vessel').addEventListener('click', locateFromSearch);
    vesselSearch.addEventListener('keydown', event => {
      if (event.key === 'Enter') locateFromSearch();
    });
    vesselSearch.addEventListener('change', () => {
      vesselSelect.value = vesselSearch.value;
    });
    applyWaypointButton.addEventListener('click', applyWaypointCorrection);
    deleteWaypointButton.addEventListener('click', deleteSelectedWaypoint);
    document.getElementById('close-waypoint').addEventListener('click', closeWaypointEditor);
    document.getElementById('close-vessel-panel').addEventListener('click', closeVesselPanel);
    vesselSelect.addEventListener('change', () => focusVessel(vesselSelect.value, false));
    window.addEventListener('resize', resizeCanvas);

    document.querySelectorAll('[data-placeholder]').forEach(button => {
      button.addEventListener('click', () => {
        setStatus(button.dataset.placeholder, '');
      });
    });

    function updateClock() {
      headerClock.textContent = new Date().toLocaleTimeString('zh-CN', {
        hour12: false,
        hour: '2-digit',
        minute: '2-digit',
        second: '2-digit'
      });
    }

    setSidebarCollapsed(document.body.classList.contains('sidebar-collapsed'));
    resizeCanvas();
    updateWaypointEditor();
    updateSelectedMetrics();
    updateClock();
    refreshState();
    window.setInterval(updateClock, 1000);
    window.setInterval(refreshState, 500);
