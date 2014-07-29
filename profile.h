#ifndef PGP_PROFILE_H
#define PGP_PROFILE_H

#include <vector>
#include <map>
#include <algorithm>
#include <string>
#include <stdio.h>
#include <sys/time.h>

namespace pgp
{

class Profile {
private:
    typedef std::map< std::string, double > TimeMap;

    TimeMap timings;
    double lastTime;

    double getCurrentTime() {
        struct timeval tp;
        gettimeofday( &tp, NULL );
        return (double)tp.tv_sec + 1.e-6 * tp.tv_usec;
    }

public:
    Profile() {
        initTimer();
    }

    void initTimer() {
        lastTime = getCurrentTime();
    }

    void reset() {
        timings.clear();
        initTimer();
    }

    void addTiming( const std::string& title ) {
        double time = getCurrentTime();
        timings[ title ] += time - lastTime;
        lastTime = time;
    }

    void getResultsAsString( std::string& results ) {
        double totalTime = 0.0;
        size_t longestString = 0;
        TimeMap::iterator it;
        for( it = timings.begin(); it != timings.end(); ++it )
        {
            totalTime += it->second;
            longestString = std::max( longestString, it->first.length() );
        }

        char formatString[64];
        char buffer[128];
        sprintf( formatString, "%%-%is : %%5.2f%%%% - %%.7fs\n", (int)longestString );
        
        results.clear();
        for( it = timings.begin(); it != timings.end(); ++it )
        {
            sprintf( buffer, formatString,
            it->first.c_str(), ( it->second / totalTime ) * 100, it->second );
            results.append( buffer );
        }
    }
};

}

#endif

//vim: ro
