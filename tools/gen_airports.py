"""Build offline airport directory from the public-domain OurAirports airports.csv."""
import csv, hashlib, json, re, sys, unicodedata
from pathlib import Path
source = Path(sys.argv[1])
records = []
seen = set()
with source.open(encoding='utf-8-sig',newline='') as f:
    for row in csv.DictReader(f):
        if row['type'] not in ('large_airport','medium_airport','small_airport'):
            continue
        i,j = row['iata_code'], row['icao_code']
        if (not i and not j) or abs(float(row['latitude_deg'])) == 90:  # no local east axis at poles
            continue
        for code,n in ((i,3),(j,4)):
            if code:
                if not re.fullmatch('[A-Z]' * n,code) or code in seen:
                    raise ValueError('Invalid or duplicate airport: '+code)
                seen.add(code)
        x,y = float(row['latitude_deg']),float(row['longitude_deg'])
        if not (-90 < x < 90 and -180 <= y <= 180):
            raise ValueError(row['ident'])
        if j == 'ZBSJ':  # Preserve the original scope reference.
            x,y = 38.2807,114.6966
        name = unicodedata.normalize('NFKD',row['name']).encode('ascii','ignore').decode()
        name = re.sub(r' (International )?Airport$', '', name)
        records.append((i,j,x,y,' '.join(name.split())[:38]))
if len(records)<11000 or not {'SJW','ZBSJ','PEK','ZBAA','PVG','ZSPD','LHR','KJFK','ZBAD'} <= seen:
    raise ValueError('Incomplete source')
output = Path(__file__).resolve().parents[1]/'src/airports.inc'
with output.open('w',encoding='ascii',newline='\n') as out:
    print('// OurAirports public domain. CSV SHA256',hashlib.sha256(source.read_bytes()).hexdigest(),file=out)
    for i,j,x,y,name in sorted(records):
        print('{"%s","%s",%.6ff,%.6ff,%s},' % (i,j,x,y,json.dumps(name)),file=out)
print('Airports:',len(records),'codes:',len(seen))
