"""Faster versions of upstream functions, with the same results.

ViTExtractor._log_bin fills the descriptor of every patch with Python loops (about 8700 GPU copies per control step)
and chunk_cosine_sim loops over the patches. With 2 CPU cores a control step took 1.4 s; the versions below compute
the same arrays with index operations. check() compares both with the upstream code.
"""
import torch


def log_bin(self, x, hierarchy=1):
    batch = x.shape[0]
    rows, cols = self.num_patches
    grid = x.permute(0, 2, 3, 1).flatten(start_dim=-2, end_dim=-1).permute(0, 2, 1)
    grid = grid.reshape(batch, grid.shape[1], rows, cols)
    ys, xs = torch.arange(rows, device=x.device), torch.arange(cols, device=x.device)
    bins = []
    for k in range(hierarchy):
        size = 3 ** k
        pooled = torch.nn.AvgPool2d(size, stride=1, padding=size // 2, count_include_pad=False)(grid)
        for dy in (-size, 0, size):
            for dx in (-size, 0, size):
                if k and dy == 0 and dx == 0:
                    continue
                bins.append(pooled[:, :, (ys + dy).clamp(0, rows - 1)][:, :, :, (xs + dx).clamp(0, cols - 1)])
    return torch.cat(bins, dim=1).flatten(start_dim=-2, end_dim=-1).permute(0, 2, 1).unsqueeze(dim=1)


def cosine_sim(x, y):
    x = x / x.norm(dim=-1, keepdim=True).clamp_min(1e-8)
    y = y / y.norm(dim=-1, keepdim=True).clamp_min(1e-8)
    return x @ y.transpose(-1, -2)


def remember_goal(extractor):
    """The goal image is the same in every control step: compute its descriptors once."""
    extract = extractor.extract_descriptors
    known = {}

    def cached(batch, **options):
        if known and torch.equal(batch, known['input']):
            return known['output']
        output = extract(batch, **options)
        if not known:  # the first call of detect_features() is for the goal image
            known.update(input=batch, output=output)
        return output

    extractor.extract_descriptors = cached


def check(extractor, chunk_cosine_sim, image_a, image_b):
    """Largest differences between the upstream and the vectorised results on two images."""
    upstream_bin = type(extractor)._log_bin
    out = []
    with torch.no_grad():
        for image in (image_a, image_b):
            extractor._extract_features(extractor.preprocess_pil(image).to(extractor.device), [11], 'token')
            tokens = extractor._feats[0].unsqueeze(1)[:, :, 1:, :]
            out.append((upstream_bin(extractor, tokens), log_bin(extractor, tokens)))
        bins = max(float((a - b).abs().max()) for a, b in out)
        slow, fast = chunk_cosine_sim(out[0][0], out[1][0]), cosine_sim(out[0][1], out[1][1])
    same = [bool((slow.argmax(d) == fast.argmax(d)).all()) for d in (-1, -2)]
    return bins, float((slow - fast).abs().max()), all(same)
