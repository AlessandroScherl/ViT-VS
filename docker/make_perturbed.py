"""Write only the perturbed posters that are needed, with the authors' generator and seed.

generate_perturbed_models.py writes 500 model folders. This wrapper runs its main() unchanged, so the random
sequence is the published one, but keeps only the model numbers given on the command line.

usage: make_perturbed.py <ibvs package dir> <output dir> <model number> [...]
"""
import os
import sys


def main():
    package, out = os.path.abspath(sys.argv[1]), os.path.abspath(sys.argv[2])
    wanted = {int(n) for n in sys.argv[3:]}
    sys.path.insert(0, package)
    import generate_perturbed_models as gen

    create = gen.create_perturbed_model

    def create_if_wanted(source, dest, image, number):
        if number in wanted:
            create(source, dest, image, number)

    gen.create_perturbed_model = create_if_wanted
    os.makedirs(os.path.join(out, 'models'), exist_ok=True)
    link = os.path.join(out, 'models', 'viso')
    if not os.path.exists(link):
        os.symlink(os.path.join(package, 'models', 'viso'), link)
    os.chdir(out)
    gen.main()


if __name__ == '__main__':
    main()
