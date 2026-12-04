Output ../../docs/demo/dashboard-sim.mp4
Set Shell "bash"
Set FontSize 15
Set Framerate 8
Set Width 1600
Set Height 900
Set Padding 16
Set Theme "Builtin Dark"
Set TypingSpeed 40ms
Hide
Type "cd /Users/kaisabaab/COURSES/Hacks/TSYP-14/tools/roidome_tui && export PS1='$ ' && clear"
Enter
Show
Sleep 500ms
Type "cargo run --release -q -- --replay sim.log --realtime"
Sleep 600ms
Enter
Sleep 74s
Type "q"
Sleep 500ms
