#!/usr/bin/env python3
"""Manual review of real permitted videos. User chooses samples, no fabricated labels."""
import argparse
import csv
from pathlib import Path
import cv2


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--video', required=True)
    parser.add_argument('--output', default='failure_samples')
    args = parser.parse_args()
    output = Path(args.output)
    output.mkdir(parents=True, exist_ok=True)
    cap = cv2.VideoCapture(args.video)
    if not cap.isOpened():
        raise SystemExit('INPUT_ERROR: cannot open ' + args.video)
    categories = {ord('1'): 'FP_REFLECTION', ord('2'): 'FN_SMALL', ord('3'): 'FN_GLARE_OCCLUDED'}
    print('Space=pause/resume, N=next frame when paused, 1=reflection FP, 2=small FN, 3=glare/occlusion FN, Esc=exit')
    print('Compare with detector output first; review CSV notes before claiming an error.')
    with (output / 'review.csv').open('a', newline='') as stream:
        writer = csv.writer(stream)
        if stream.tell() == 0:
            writer.writerow(['video', 'frame', 'timestamp_ms', 'category', 'image', 'notes_required'])
        paused = False
        advance = True
        frame_index = 0
        while True:
            if advance:
                ok, frame = cap.read()
                if not ok:
                    break
                frame_index += 1
            cv2.imshow('review', frame)
            key = cv2.waitKey(30) & 0xff
            if key == 27:
                break
            if key == ord(' '):
                paused = not paused
            if key in categories:
                category = categories[key]
                destination = output / category
                destination.mkdir(exist_ok=True)
                image = destination / f'{Path(args.video).stem}_{frame_index:08d}.png'
                if not cv2.imwrite(str(image), frame):
                    raise RuntimeError('OUTPUT_ERROR: ' + str(image))
                writer.writerow([args.video, frame_index, cap.get(cv2.CAP_PROP_POS_MSEC), category, str(image),
                                 'Fill observed detector error, pipeline stage and config version'])
                stream.flush()
                print('Saved', image)
            advance = not paused or key == ord('n')
    cap.release()
    cv2.destroyAllWindows()


if __name__ == '__main__':
    main()
