import re,sys
c=open(sys.argv[1]).read()
fn='''
function dbgBool(context is Context, id is Id, def is map)
{
    try
    {
        opBoolean(context, id, def);
    }
    catch (e)
    {
        throw regenError("BOOL FAIL at " ~ toString(id));
    }
}
'''
i=c.index('\nfunction ')
c=c[:i]+fn+c[i:]
c=re.sub(r'opBoolean\(context, (?!id, def)', 'dbgBool(context, ', c)
open(sys.argv[2],'w').write(c)
