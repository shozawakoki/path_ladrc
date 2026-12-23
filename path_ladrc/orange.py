"""Orange2026B telemetry helpers. Never send or store raw GNSS strings."""
import math


def gga_quality(data):
    """Parse the HDT:... GGA:... String consumed by orange_gnss."""
    try:
        fields=data.split('GGA:',1)[1].strip().split(',')
        if not fields[0].endswith('GGA'):
            raise ValueError('sentence')
        fix,sv=int(fields[6]),int(fields[7])
        hdop=float(fields[8]) if fields[8] else math.nan
        if not (0<=fix<=9 and 0<=sv<=999 and
                (not fields[8] or (math.isfinite(hdop) and hdop>=0))):
            raise ValueError('range')
        return dict(parsed=1,fix=fix,satellites=sv,hdop=hdop)
    except (IndexError,ValueError,AttributeError):
        return dict(parsed=0,fix=-1,satellites=-1,hdop=math.nan)


def check_stream(publishers,count,age,timeout,errors):
    problems=sorted(errors)
    if len(publishers)!=1:
        problems.append('publisher_count='+str(len(publishers)))
    if count<2:
        problems.append('insufficient_messages')
    elif age>timeout:
        problems.append('stale')
    return problems
