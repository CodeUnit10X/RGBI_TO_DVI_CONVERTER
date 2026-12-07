#include <conio.h>
#include <stdio.h>
#include <stdlib.h>
#include <unistd.h>

#include "modetest.h"

int main(int argc, char** argv) {

    bool interactive = false;
    bool info = false;
    int mode = -1;
    int pattern = -1;
    {
        int c;
        while( (c = getopt(argc, argv, "m:p:iI")) != -1) {
            switch(c) {
                case 'm':
                {
                    mode = atoi(optarg);
                    break;
                }
                case 'p':
                {
                    pattern = atoi(optarg);
                    break;
                }
                case 'I':
                {
                    info = true;
                    break;
                }
                case 'i':
                {
                    interactive = true;
                    break;
                }
                default:
                    break;
            };
        }
    }

    ModeTest mode_test;
    if(info) {
        if((mode_test.get_adapter() != NULL) && (mode_test.get_monitor() != NULL)) {
            printf("display = %s, monitor = %s, mode = %d\n", mode_test.get_adapter(), mode_test.get_monitor(), mode_test.get_mode());

            getch();
        } else {
            printf("could not get adapter and monitor info!  <press any key>\n");
        }

        return 1;
    }

    if(!interactive) {

        if(mode_test.set_mode((Modes)mode)) {
            if(!mode_test.update_pattern(pattern)) {
                printf("failed to set pattern %d <press any key>\n", pattern);
                getch();
                return -1;
            }
        } else {
            printf("failed to set mode %d <press any key>\n", mode);
            getch();
            return -1;
        }
        getch();
        return 1;
    }

    //proceed to interfactive mode
    mode_test.set_mode(mode_test.get_next_mode());
    mode_test.update_pattern();

    bool done = false;
    while(!done) {
        int c = getch();
        switch(c) {
            case 0:
            case 0xE0:
            {
                //extended key (arrows, F-keys): the second code is in the
                //next getch(), swallow it
                getch();
                break;
            }
            case 0x1b:
            {
                done = true;
                break;
            }
            case 'p':
            case 'P':
            {
                if (mode_test.is_grfx_mode()) {
                    mode_test.update_pattern();
                } else {
                    //bars and box need graphics, so a text mode just
                    //alternates between the mode info and the character set
                    mode_test.update_pattern( (mode_test.get_last_pattern() == 1) ? 0 : 1);
                }
                break;
            }
            case 'm':
            case 'M':
            {
                mode_test.set_mode(mode_test.get_next_mode());
                mode_test.update_pattern(0);
                break;
            }
            default:
                break;
        };
    }

    return 0;
}
