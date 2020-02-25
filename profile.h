#ifndef PROFILE_H
#define PROFILE_H

#include <vector>
#include <map>
#include <algorithm>
#include <string>
#include <stdio.h>
#include <time.h>

#include <UT/UT_StopWatch.h>
#include <UT/UT_StringMap.h>


namespace pgp
{
    class Profile {
        private:
            typedef std::map< std::string, double > TimeMap;

            TimeMap timings;
            clock_t lastTime;

            double getCurrentTime() 
            {
                return clock();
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
                clock_t time = getCurrentTime();
                timings[ title ] += ( time - lastTime ) / CLOCKS_PER_SEC;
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

    class ProfileHDK {
        private:
            typedef UT_StringMap< UT_StopWatch > TimeMap;

            TimeMap timings;
            UT_StopWatch globaltimer;
            UT_StringHolder globalevent;
            // FInish UT_StringMap y UT_StringHolder

        public:
            ProfileHDK() 
            {
                globalevent = "Elapsed Time";
                initTimer();
            }

            ProfileHDK(const char *event) 
            {
                globalevent = event;
                initTimer();
            }

            void initTimer(const char *event=0) 
            {
                if(!event)
                    globaltimer.start();
                else
                {
                    //UT_DeepString myEvent(event);
                    UT_StringHolder myEvent(event);
                    //UT_StopWatch timer;
                    if(timings.find(myEvent) != timings.end() )
                        timings[ myEvent ].start();
                }
            }

            void stopTimer(const char *event=0) 
            {
                if(!event)
                    globaltimer.stop();
                else
                {
                    UT_StringHolder myEvent(event);
                    if( timings.find(myEvent) != timings.end() )
                        timings[ myEvent ].stop();
                }
            }

            void resumeTimer(const char *event=0) 
            {
                if(!event)
                    globaltimer.resume();
                else
                {
                    UT_StringHolder myEvent(event);
                    if( timings.find(myEvent) != timings.end() )
                        timings[ myEvent ].resume();
                }
            }

            void reset() 
            {
                timings.clear();
                initTimer();
            }

            void reset( const char *event ) 
            {
                timings.clear();
                globalevent = event;
                initTimer();
            }

            void addTiming( const char *title ) 
            {
                UT_StopWatch timer;
                UT_StringHolder key(title);
                timings[ title ] = timer;
                initTimer(key.buffer());
            }

            void getResultsAsString( UT_String &results ) 
            {
                globaltimer.stop();
                double totalTime = globaltimer.getTime();
                size_t longestString = 0;
                //TimeMap::iterator it;
                //for( TimeMap::iterator it = timings.begin(); it != timings.end(); ++it )
                //{
                    //totalTime += it->second.getTime();
                    //longestString = (size_t)SYSmax( longestString, (size_t)it->first.length() );
                //}

                results.clear();
                UT_String buffer;
                UT_String formatString;
                formatString.sprintf("%%-%is : %%.7fs\n", (int)longestString );
                buffer.sprintf(formatString.buffer(),
                        globalevent.buffer(), 
                        totalTime);
                results += buffer;
                // FIXME: Arreglar padding del string para que todo salga
                // alineado.
                formatString.sprintf("  %%-%is : %%5.2f%%%% - %%.7fs\n", (int)longestString );

                for( TimeMap::iterator it = timings.begin(); it != timings.end(); ++it )
                {
                    buffer.sprintf(formatString.buffer(),
                            it->first.buffer(), 
                            totalTime > 0 ? ( it->second.getTime() / totalTime ) * 100 : 0, 
                            it->second.getTime() );
                    results += buffer;
                }
            }
    };
}

#endif

//vim: ro
