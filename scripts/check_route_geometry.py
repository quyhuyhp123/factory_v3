import json,sys
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]; sys.path.insert(0,str(ROOT))
from navigation.route_manager import RouteManager
from navigation.lane_map import LaneMap
from navigation.occupancy_grid import OccupancyGrid

def build_grid():
 # Office map: the corridor polygon is the static geometry; furniture/people
 # come from the live scene at runtime, so the offline check uses lanes only.
 m=json.loads((ROOT/'configs/navigation_map_v2.json').read_text())
 return OccupancyGrid(LaneMap(m))
if __name__=='__main__':
 grid=build_grid(); manager=RouteManager(json.loads((ROOT/'configs/factory_v2.json').read_text())); report={}
 for rid in manager.all_routes():
  try:
   p=manager.validate(grid,rid); report[rid]={'status':'VALID_GEOMETRY','length_m':p['length_m'],'ordered_nodes':p['waypoints'],'segments':[{'id':e['id'],'path':e['path']} for e in p['edges']]}
  except Exception as ex: report[rid]={'status':'INVALID_ROUTE_SEGMENT','error':str(ex)}
 (ROOT/'docs/navigation/multi_route_geometry.json').write_text(json.dumps(report,indent=2)); print(json.dumps({rid:{k:v for k,v in row.items() if k not in ['segments','ordered_nodes']} for rid,row in report.items()}))
 if any(row['status']!='VALID_GEOMETRY' for row in report.values()): raise SystemExit(1)
