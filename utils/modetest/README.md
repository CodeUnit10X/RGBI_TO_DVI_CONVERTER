This is a simple test pattern generator for real mode 8086 systems.  It requires openwatcom v2, and thus is written in c++98.

'''wcl -dos -0 -mc main.cpp modetest.cpp -fe=modetest.exe'''


usage:  modetest.exe -m <mode number> -p <pattern number>

pattern 1: text mode test
pattern 2: colorbars
pattern 3: border box

keep in mind a text wont show a graphic, and likewise.  This is real basic but somewhat useful.
  
