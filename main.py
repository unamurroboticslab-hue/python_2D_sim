import sys
import numpy as np
import argparse
from concurrent.futures import ProcessPoolExecutor, as_completed

from json_files.read_json import read_general
from EXP.experiment import *

def str2bool( value ):
    """Parse a command line boolean. Needed because type=bool makes any
    non-empty string true, so -viewing false used to enable the viewer."""
    if isinstance(value, bool):
        return value
    if value.lower() in ("true", "t", "yes", "y", "1"):
        return True
    if value.lower() in ("false", "f", "no", "n", "0"):
        return False
    raise argparse.ArgumentTypeError(f"expected a boolean value, got '{value}'")

def preamble( ):
    parser = argparse.ArgumentParser()
    parser.add_argument("-seed", type=int, help="add a custom seed for numpy random seeding")
    parser.add_argument("-file", type=str, help="add a required json_files/file_name with details of the experiment")
    parser.add_argument("-viewing", type=str2bool, nargs="?", const=True, help="if true it triggers the graphical mode")
    parser.set_defaults(seed = None, viewing=False)
    args = parser.parse_args()
    
    if args.seed is not None:
        n_seed = args.seed
    else:
        n_seed = None
        
    if not args.file:
        print("Add -f or -file followed by a json_files/file_name with details of the experiment")
        exit(0)
    else:
        json_file = args.file
    
    if not args.viewing:
        flag_viewing = False
    else:
        flag_viewing = True

    return n_seed, json_file, flag_viewing

    
if __name__ == "__main__" :
    
    n_seed = None
    flag_viewing = False
    json_file = ""
    n_seed, json_file, flag_viewing = preamble( )
    
    num_trials, num_iterations, seed_from_file, delta_t = read_general(json_file)
    if n_seed == None:
        n_seed = seed_from_file    
    np.random.seed(n_seed)
    
    my_exp = Exp( json_file=json_file, num_trials=num_trials, num_iterations=num_iterations, delta_t=delta_t )
    
    if flag_viewing:
        # Imported here so headless runs do not require Qt or OpenGL
        from PyQt6.QtWidgets import QApplication
        from GRAPHICS.interface import MainWindow

        app = QApplication([]) # create the QApplication
        window = MainWindow( my_exp, delta_t ) # create the main window
        window.show()
        app.exec() # start the event loop
    else:
        my_exp.init_all_trials()
 
        with ProcessPoolExecutor() as executor:
            futures = [executor.submit(my_exp.engine, i) for i in range(num_trials)]
            for future in as_completed(futures):
                print(future.result())
            
        # with concurrent.futures.ThreadPoolExecutor(max_workers=num_trials) as executor:
        #     id = {executor.submit(my_exp.engine, trial_id): trial_id for trial_id in range(num_trials)}
        #     for f in concurrent.futures.as_completed(id):
        #         print(id[f], f.result())
                
        sys.exit()
    