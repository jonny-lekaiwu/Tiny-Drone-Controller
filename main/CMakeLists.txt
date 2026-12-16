set(COMPONENT_SRCDIRS ".") 
set(COMPONENT_ADD_INCLUDEDIRS ".") 
set(COMPONENT_EMBED_TXTFILES)  
register_component() 
target_compile_options(${COMPONENT_LIB} PRIVATE -O2) 
       