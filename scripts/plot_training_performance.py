"""Draw traffic-performance graphs from an existing training_report.json."""
import argparse
import json
from pathlib import Path
from training_performance import save_training_performance


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('report',type=Path)
    parser.add_argument('--output',type=Path,help='Output folder; defaults to a performance folder beside the report')
    args=parser.parse_args()
    report=json.loads(args.report.read_text(encoding='utf-8-sig'))
    offline=report.get('offline',{}).get('history',{})
    live=report.get('live') or dict(episodes=report.get('online_episodes',[]))
    result=save_training_performance(live,offline,args.output or args.report.parent/'performance')
    if not result['figures']:print('No measured traffic history was recorded in this report; TD loss cannot reconstruct waiting-time rollouts.')
    print(json.dumps(result,indent=2))


if __name__=='__main__':main()
