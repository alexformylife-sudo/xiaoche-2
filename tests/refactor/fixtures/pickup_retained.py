from pathlib import Path
code=Path(__file__).with_name('pickup_template.py').read_text()
clock=Path(__file__).with_name('r2_confirm.py').read_text().split('cycle_header=r"""',1)[1].split('"""',1)[0]
code=code.replace("static jmp_buf end;","TestDwt test_dwt; TestCoreDebug test_core_debug; uint32_t SystemCoreClock=72000000U;\nstatic unsigned confirmReady;\nstatic jmp_buf end;")
code=code.replace("if(top>=3&&grabs", "if(confirmReady){ DWT->CYCCNT += 7200000U; tick+=100U; confirmReady=0; top--; if(which==23||(which==27&&vs==20))Sim_SetTrack(TRACK_M); }\n  if(top>=3&&grabs")
code=code.replace("__real_road_2();inR2=0;", "__real_road_2();inR2=0;\n if(!grabs&&Road_R2PickupPending())confirmReady=1;")
code=code.replace(" opts=",' (t/"cycle.h").write_text('+repr(clock)+')\n opts=')
code=code.replace(' cmd("cc",*opts,"-Dmain',' opts+=["-include",str(t/"cycle.h")]\n cmd("cc",*opts,"-Dmain')
code=code.replace('range(29)','range(29)')
exec(code)
