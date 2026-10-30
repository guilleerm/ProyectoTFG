import re
def strip(raw):
    out = []; i = 0; n = len(raw)
    while i < n:
        if raw.startswith('//', i):
            j = raw.find('\n', i); j = n if j < 0 else j; out.append(' ' * (j - i)); i = j
        elif raw.startswith('/*', i):
            j = raw.find('*/', i + 2); j = n if j < 0 else j + 2; out.append(re.sub(r'[^\n]', ' ', raw[i:j])); i = j
        elif raw[i] in '"\'':
            q = raw[i]; j = i + 1
            while j < n and raw[j] != q: j += 2 if raw[j] == '\\' else 1
            out.append(q + ' ' * (j - i - 1) + q); i = j + 1
        else:
            out.append(raw[i]); i += 1
    return ''.join(out)

