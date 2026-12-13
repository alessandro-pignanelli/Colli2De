import sys
import re
import os

COLUMNS = ['status', 'threshold (ms)', 'median (ms)', 'avg (ms)', 'min (ms)', 'max (ms)']


def trim(s):
    return s.strip()


def is_sep_line(line):
    return bool(re.match(r'^[ \t\-|]+$', line))


def split_row(line):
    parts = [trim(p) for p in line.split('|')]
    while parts and parts[-1] == '':
        parts.pop()
    return parts


def read_header(parts):
    # The benchmark name may itself contain '|', so columns are located from the right.
    header = [p.lower() for p in parts]
    if 'status' not in header:
        return None
    first_value_column = header.index('status')
    return {name: index - len(header) for index, name in enumerate(header) if index >= first_value_column}


def parse_file(filepath, file_idx, out_f):
    filebase = os.path.basename(filepath)
    columns = None
    with open(filepath, 'r', encoding='utf-8') as f:
        for line in f:
            line = line.rstrip('\n\r')
            if is_sep_line(line) or '|' not in line:
                continue
            parts = split_row(line)
            if re.match(r'^[Bb]enchmark[ ]+[Nn]ame$', parts[0]):
                columns = read_header(parts)
                continue
            if columns is None:
                continue
            value_count = len(columns)
            if len(parts) <= value_count:
                continue
            name = ' | '.join(p for p in parts[:-value_count] if p)
            if not name:
                continue
            values = {key: parts[offset] for key, offset in columns.items()}
            if 'median (ms)' not in values:
                values['median (ms)'] = values.get('avg (ms)', '')
            row = [str(file_idx), filebase, name] + [values.get(column, '') for column in COLUMNS]
            out_f.write('\t'.join(row) + '\n')


def main():
    if len(sys.argv) < 3:
        print("Usage: compare_tests_parse.py <output_file> <file1.md> [file2.md ...]", file=sys.stderr)
        sys.exit(1)

    output_file = sys.argv[1]
    input_files = sys.argv[2:]

    try:
        with open(output_file, 'w', encoding='utf-8') as out_f:
            for file_idx, filepath in enumerate(input_files, start=1):
                try:
                    parse_file(filepath, file_idx, out_f)
                except Exception as e:
                    print(f"Error processing {filepath}: {e}", file=sys.stderr)
                    sys.exit(1)
    except Exception as e:
        print(f"Error writing to {output_file}: {e}", file=sys.stderr)
        sys.exit(1)


if __name__ == '__main__':
    main()
